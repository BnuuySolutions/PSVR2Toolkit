#include "share_manager_hooks.h"

#include "cross_ipc.h"
#include "hmd_device_camera.h"
#include "hmd_driver_loader.h"
#include "share_manager.h"
#include "../misc/hook_lib.h"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

namespace psvr2_toolkit {

static const char *GetHostStringPtr(const void *hostStrObj) {
  if (!hostStrObj)
    return "";
  const size_t *ptr = reinterpret_cast<const size_t *>(hostStrObj);
  size_t capacity = ptr[3];
  if (capacity > 15) {
    return *reinterpret_cast<const char *const *>(hostStrObj);
  } else {
    return reinterpret_cast<const char *>(hostStrObj);
  }
}

// We need these _Hook versions because std::string is not the same when
// building in Release and Debug. If we don't, it crashes/writes garbage when
// PSVR2TK is built as Debug. Also if our std::string changes because of the
// compiler or whatnot, we'd crash regardless.

static uint32_t ReadStringConfig_Hook(ShareManager &self, int configId, void *outStrObj) {
  std::string tempStr;
  uint32_t counter = self.ReadStringConfig(configId, tempStr);

  if (outStrObj) {
    uint64_t baseAddress = HmdDriverLoader::Instance()->GetBaseAddress();
    using AssignStringFn = void *(*)(void *target, const char *source, size_t length);
    auto AssignString = reinterpret_cast<AssignStringFn>(baseAddress + 0x4e8f0);

    AssignString(outStrObj, tempStr.c_str(), tempStr.length());
  }

  return counter;
}

static void WriteConfigString_Hook(ShareManager &self, int configId, const void *strObj) {
  if (configId < 0 || configId >= SC_Max)
    return;

  const char *str = GetHostStringPtr(strObj);
  self.WriteConfigString(configId, str);
}

static std::thread g_cameraMonitorThread;
static std::mutex g_cameraMonitorMutex;
static std::condition_variable g_cameraMonitorCv;
static bool g_cameraMonitorStop = false;

static void CameraMonitorThread(ShareManager *self) {
  if (!self)
    return;

  IIpcEvent *imageEvent = self->GetIpcEvent(SR_Image);
  VRSharedMemory *pMem = self->GetSharedMemory();

  // Seed the event as signaled so we don't get a false positive on the first check
  if (imageEvent) {
    IpcEvent_Set(imageEvent);
  }

  uint8_t lastPlayAreaVal = 0;
  uint64_t lastPlayAreaChangeTime = 0;
  uint64_t lastEventResetTime = 0;

  if (pMem) {
    lastPlayAreaVal = reinterpret_cast<uint8_t *>(pMem)[0x9DD1];
    lastPlayAreaChangeTime = GetTickCount64();
  }

  std::unique_lock<std::mutex> lock(g_cameraMonitorMutex);
  while (!g_cameraMonitorStop && !self->IsExiting()) {
    lock.unlock();

    uint64_t currentTimeMs = GetTickCount64();

    // Check if the event is being reset
    bool eventActive = false;
    if (imageEvent) {
      bool isEventReset = !IpcEvent_Wait(imageEvent, 0);
      if (isEventReset) {
        lastEventResetTime = currentTimeMs;
      }
      eventActive = (currentTimeMs - lastEventResetTime) < 3000;
    }

    // Check if play area app is active
    bool playAreaActive = false;
    if (pMem) {
      uint8_t currentPlayAreaVal = reinterpret_cast<uint8_t *>(pMem)[0x9DD1];
      if (currentPlayAreaVal != lastPlayAreaVal) {
        lastPlayAreaVal = currentPlayAreaVal;
        lastPlayAreaChangeTime = currentTimeMs;
      }
      playAreaActive = (currentTimeMs - lastPlayAreaChangeTime) < 3000;
    }

    if (g_pHmdDeviceCamera) {
      g_pHmdDeviceCamera->SetUserBit(CameraUser_Ipc, eventActive);
      g_pHmdDeviceCamera->SetUserBit(CameraUser_PlayArea, playAreaActive);
    }

    // If the camera is not actually streaming frames, we must keep setting the event
    // so any client waiting on it can be detected.
    bool cameraIsStreaming = (g_pHmdDeviceCamera != nullptr && g_pHmdDeviceCamera->CameraStreamEnabled());
    if (!cameraIsStreaming && imageEvent) {
      IpcEvent_Set(imageEvent);
    }

    lock.lock();
    g_cameraMonitorCv.wait_for(lock, std::chrono::milliseconds(500), [] { return g_cameraMonitorStop; });
  }
}

void ShareManagerHooks::StartCameraMonitor() {
  StopCameraMonitor();

  ShareManager *self = ShareManager::GetInstance();
  if (!self)
    return;

  {
    std::lock_guard<std::mutex> lock(g_cameraMonitorMutex);
    g_cameraMonitorStop = false;
  }
  g_cameraMonitorThread = std::thread(&CameraMonitorThread, self);
}

void ShareManagerHooks::StopCameraMonitor() {
  {
    std::lock_guard<std::mutex> lock(g_cameraMonitorMutex);
    g_cameraMonitorStop = true;
  }
  g_cameraMonitorCv.notify_all();

  if (g_cameraMonitorThread.joinable()) {
    g_cameraMonitorThread.join();
  }
}

void ShareManagerHooks::InstallHooks() {
  static HmdDriverLoader *pHmdDriverLoader = HmdDriverLoader::Instance();
  uint64_t baseAddress = pHmdDriverLoader->GetBaseAddress();

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15bbd0), reinterpret_cast<void *>(&ShareManager::GetInstance));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15bcf0), reinterpret_cast<void *>(&ShareManager::InitializeInstance));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e360), reinterpret_cast<void *>(&ShareManager::ShutdownInstance));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x158600), reinterpret_cast<void *>(&ShareManager::Initialize));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e0b0), reinterpret_cast<void *>(&ShareManager::RegisterEventCallback));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x157f70), reinterpret_cast<void *>(&ShareManager::WaitDynamicEvent));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d270), reinterpret_cast<void *>(&ShareManager::GetIntConfig));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f3d0), reinterpret_cast<void *>(&ShareManager::SetIntConfig));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d3d0), reinterpret_cast<void *>(&ReadStringConfig_Hook));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f470), reinterpret_cast<void *>(&WriteConfigString_Hook));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d730), reinterpret_cast<void *>(&ShareManager::ReadLogStrings));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f8c0), reinterpret_cast<void *>(&ShareManager::WriteLogString));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15dda0), reinterpret_cast<void *>(&ShareManager::UpdateProcessExitCodes));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b950), reinterpret_cast<void *>(&ShareManager::ReadIntConfigSafe));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15cf20), reinterpret_cast<void *>(&ShareManager::ReadCommon_0x10));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ebe0), reinterpret_cast<void *>(&ShareManager::WriteCommon_0x10));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15dae0), reinterpret_cast<void *>(&ShareManager::ReadCommon_0x18));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15c7e0), reinterpret_cast<void *>(&ShareManager::ReadCommon_0x9dd0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e520), reinterpret_cast<void *>(&ShareManager::WriteCommon_0x9dd0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15c840), reinterpret_cast<void *>(&ShareManager::ReadCommon_0xc72c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e580), reinterpret_cast<void *>(&ShareManager::WriteCommon_0xc72c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15da80), reinterpret_cast<void *>(&ShareManager::ReadPlayareaSetup_0xc814));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fba0), reinterpret_cast<void *>(&ShareManager::WritePlayareaSetup_0xc814));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15c920), reinterpret_cast<void *>(&ShareManager::ReadArmModel_0x84a4));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e670), reinterpret_cast<void *>(&ShareManager::WriteArmModel_0x84a4));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ca50), reinterpret_cast<void *>(&ShareManager::ReadBtQualityInfo_0x9170));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e7a0), reinterpret_cast<void *>(&ShareManager::WriteBtQualityInfo_0x9170));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15a070), reinterpret_cast<void *>(&ShareManager::AcquireImageWriteSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15a160), reinterpret_cast<void *>(&ShareManager::AcquireInputWriteSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15a250), reinterpret_cast<void *>(&ShareManager::AcquirePoseWriteSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b6a0), reinterpret_cast<void *>(&ShareManager::CommitImageWriteSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b780), reinterpret_cast<void *>(&ShareManager::CommitInputWriteSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b830), reinterpret_cast<void *>(&ShareManager::CommitPoseWriteSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x159970), reinterpret_cast<void *>(&ShareManager::AcquireImageReadSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x159b60), reinterpret_cast<void *>(&ShareManager::AcquireInputReadSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x159dc0), reinterpret_cast<void *>(&ShareManager::AcquirePoseReadSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b4d0), reinterpret_cast<void *>(&ShareManager::CommitImageReadSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b550), reinterpret_cast<void *>(&ShareManager::CommitInputReadSlot));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15b600), reinterpret_cast<void *>(&ShareManager::CommitPoseReadSlot));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15c610), reinterpret_cast<void *>(&ShareManager::TryAcquireShareMutex));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e260), reinterpret_cast<void *>(&ShareManager::AcquireShareMutex));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e4f0), reinterpret_cast<void *>(&ShareManager::ReleaseShareMutex));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x159940), reinterpret_cast<void *>(&ShareManager::TryAcquireLibpadMutex));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e230), reinterpret_cast<void *>(&ShareManager::ReleaseLibpadMutex));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e480), reinterpret_cast<void *>(&ShareManager::ReleaseMutexByIndex));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e2a0), reinterpret_cast<void *>(&ShareManager::ClearLogEventFlag));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e2f0), reinterpret_cast<void *>(&ShareManager::SetGlobalEventFlag));

  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d8d0), reinterpret_cast<void *>(&ShareManager::ReadPlayareaResult));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fa80), reinterpret_cast<void *>(&ShareManager::WritePlayareaResult));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f9d0), reinterpret_cast<void *>(&ShareManager::WriteFwInfo2_0x9280));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e4a0), reinterpret_cast<void *>(&ShareManager::WaitShareEvent));

  // Group 1: Status
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15db30), reinterpret_cast<void *>(&ShareManager::ReadStatus_0x2c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fc00), reinterpret_cast<void *>(&ShareManager::WriteStatus_0x2c));

  // Group 2: Calibration Blocks
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15cc60), reinterpret_cast<void *>(&ShareManager::ReadCalib_0x70));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e990), reinterpret_cast<void *>(&ShareManager::WriteCalib_0x70));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15cd30), reinterpret_cast<void *>(&ShareManager::ReadCalib_0x170));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ea40), reinterpret_cast<void *>(&ShareManager::WriteCalib_0x170));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15cb00), reinterpret_cast<void *>(&ShareManager::ReadCalib_0x370));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e850), reinterpret_cast<void *>(&ShareManager::WriteCalib_0x370));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15cbc0), reinterpret_cast<void *>(&ShareManager::ReadCalib_0x3f0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e910), reinterpret_cast<void *>(&ShareManager::WriteCalib_0x3f0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d460), reinterpret_cast<void *>(&ShareManager::ReadCalib_0x41c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f610), reinterpret_cast<void *>(&ShareManager::WriteCalib_0x41c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ce00), reinterpret_cast<void *>(&ShareManager::ReadCalib_0x50c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15eb00), reinterpret_cast<void *>(&ShareManager::WriteCalib_0x50c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ce90), reinterpret_cast<void *>(&ShareManager::ReadCalib_0xd0c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15eb70), reinterpret_cast<void *>(&ShareManager::WriteCalib_0xd0c));

  // Groups 12-19: Configs & Info
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d550), reinterpret_cast<void *>(&ShareManager::ReadImageSetting_0x803c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f6f0), reinterpret_cast<void *>(&ShareManager::WriteImageSetting_0x803c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15c9d0), reinterpret_cast<void *>(&ShareManager::ReadBlobConfig_0x8058));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15e720), reinterpret_cast<void *>(&ShareManager::WriteBlobConfig_0x8058));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d6b0), reinterpret_cast<void *>(&ShareManager::ReadIrCamSetting_0x807c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f850), reinterpret_cast<void *>(&ShareManager::WriteIrCamSetting_0x807c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15cfd0), reinterpret_cast<void *>(&ShareManager::ReadContConfig_0x8098));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f110), reinterpret_cast<void *>(&ShareManager::WriteContConfig_0x8098));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d090), reinterpret_cast<void *>(&ShareManager::ReadContLedInfo_0x855c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f1d0), reinterpret_cast<void *>(&ShareManager::WriteContLedInfo_0x855c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d1e0), reinterpret_cast<void *>(&ShareManager::ReadFwInfo1_0x922c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f330), reinterpret_cast<void *>(&ShareManager::WriteFwInfo1_0x922c));

  // Groups 20-24: Application & Debug
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d860), reinterpret_cast<void *>(&ShareManager::ReadFwInfo2_0x9280));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15df60), reinterpret_cast<void *>(&ShareManager::ReadVrDialog_0x9ae0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ff00), reinterpret_cast<void *>(&ShareManager::WriteVrDialog_0x9ae0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15c8a0), reinterpret_cast<void *>(&ShareManager::ReadApplication_0x9b3c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15dff0), reinterpret_cast<void *>(&ShareManager::ReadVrTraceData_0x9b7c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15ffa0), reinterpret_cast<void *>(&ShareManager::WriteVrTraceData_0x9b7c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d100), reinterpret_cast<void *>(&ShareManager::ReadDebugData_0x9c8c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f250), reinterpret_cast<void *>(&ShareManager::WriteDebugData_0x9c8c));

  // Groups 30-34: Telemetry & Setup
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15df00), reinterpret_cast<void *>(&ShareManager::ReadSceneInfo_0x9de4));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fe90), reinterpret_cast<void *>(&ShareManager::WriteSceneInfo_0x9de4));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15dba0), reinterpret_cast<void *>(&ShareManager::ReadTelDevInfo_0xa984));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fc70), reinterpret_cast<void *>(&ShareManager::WriteTelDevInfo_0xa984));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15dc60), reinterpret_cast<void *>(&ShareManager::ReadTelTrkInfo_0xaaa0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fd40), reinterpret_cast<void *>(&ShareManager::WriteTelTrkInfo_0xaaa0));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15dcd0), reinterpret_cast<void *>(&ShareManager::ReadTelPcInfo_0xc600));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15fdc0), reinterpret_cast<void *>(&ShareManager::WriteTelPcInfo_0xc600));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15d5d0), reinterpret_cast<void *>(&ShareManager::ReadInitSetup_0xc73c));
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x15f760), reinterpret_cast<void *>(&ShareManager::WriteInitSetup_0xc73c));
}

} // namespace psvr2_toolkit
