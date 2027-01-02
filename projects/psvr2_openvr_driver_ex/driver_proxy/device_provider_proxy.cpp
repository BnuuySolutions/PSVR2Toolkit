#include "device_provider_proxy.h"

#include "command_thread.h"
#include "caesar_usb_thread.h"
#include "config.h"
#include "driver_context_proxy.h"
#include "driver_hooks/aston_manager_hooks.h"
#include "driver_hooks/caesar_manager_hooks.h"
#include "driver_hooks/config_manager_hooks.h"
#include "driver_hooks/hmd_device_hooks.h"
#include "driver_hooks/ir_tracker_hooks.h"
#include "driver_hooks/libpad_hooks.h"
#include "driver_hooks/relocalizer_thread_hooks.h"
#include "driver_hooks/sense_device_hooks.h"
#include "driver_hooks/usb_thread_hooks.h"
#include "driver_hooks/vr_dialog_manager_hooks.h"
#include "driver_hooks/share_manager_hooks.h"
#include "hmd_driver_loader.h"
#include "../misc/hook_lib.h"
#include "trigger_effect_manager.h"
#include "../misc/util.h"
#include "../misc/driver_settings.h"

#include <windows.h>
#include "sense_controller.h"
#include "custom_share_manager.h"

namespace psvr2_toolkit {

DeviceProviderProxy *DeviceProviderProxy::m_pInstance = nullptr;

DeviceProviderProxy::DeviceProviderProxy() : m_initOnce(false), m_pDeviceProvider(nullptr) {}

DeviceProviderProxy *DeviceProviderProxy::Instance() {
  if (!m_pInstance) {
    m_pInstance = new DeviceProviderProxy;
  }

  return m_pInstance;
}

void DeviceProviderProxy::SetDeviceProvider(vr::IServerTrackedDeviceProvider *pDeviceProvider) { m_pDeviceProvider = pDeviceProvider; }

vr::EVRInitError DeviceProviderProxy::Init(vr::IVRDriverContext *pDriverContext) {
#if _DEBUG
  Sleep(2000);
#endif

  VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

  if (!m_initOnce) {
    InitOnce();
    m_initOnce = true;
  }

  CustomShareManager::createSingleton();
  CustomShareManager::getSingleton()->setupCAPIPath();

  CommandThread::Initialize();

  static DriverContextProxy *pDriverContextProxy = DriverContextProxy::Instance();
  pDriverContextProxy->SetDriverContext(pDriverContext);

  vr::EVRInitError error = m_pDeviceProvider->Init(pDriverContextProxy);

  if (error != vr::EVRInitError::VRInitError_None) {
    // We need to clean up too if driver init failed.
    ShareManagerHooks::StopCameraMonitor();
    CommandThread::Stop();
    CaesarUsbThread::Stop();
  } else {
    ShareManagerHooks::StartCameraMonitor();
  }

  static bool isRunningOnWine = Util::IsRunningOnWine();

  // Only initialize compositor plugin if there was no errors initializing the original device provider.
  if (error == vr::EVRInitError::VRInitError_None) {
    if (DriverSettings::GetBool(STEAMVR_SETTINGS_ENABLE_HDR, SETTING_ENABLE_HDR_DEFAULT_VALUE)) {
      if (!isRunningOnWine) {
        m_pDisplayRedirectDevice = new DummyDisplayRedirectDevice;
        if (!vr::VRServerDriverHost()->TrackedDeviceAdded("psvr2_toolkit_compositor_plugin", vr::TrackedDeviceClass_DisplayRedirect, m_pDisplayRedirectDevice)) {
          Util::DriverLog("Display redirect device required for compositor plugin could not be added, HDR will not be enabled.");
        }
      } else {
        Util::DriverLog("Enabling HDR while running on Wine is not supported, HDR will not be enabled.");
      }
    }
  }

  return error;
}

void DeviceProviderProxy::Cleanup() {
  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_ENHANCED_HAPTICS, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE)) {
    SenseController::Destroy();
  }

  ShareManagerHooks::StopCameraMonitor();
  CommandThread::Stop();

  m_pDeviceProvider->Cleanup();

  // The cleanup call above handles joining all CaesarUsbThread instances.
  // We're taking care of tearing down global stuff like the libusb event thread.
  CaesarUsbThread::Stop();

  VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

const char *const *DeviceProviderProxy::GetInterfaceVersions() { return m_pDeviceProvider->GetInterfaceVersions(); }

void DeviceProviderProxy::RunFrame() { m_pDeviceProvider->RunFrame(); }

bool DeviceProviderProxy::ShouldBlockStandbyMode() { return m_pDeviceProvider->ShouldBlockStandbyMode(); }

void DeviceProviderProxy::EnterStandby() { m_pDeviceProvider->EnterStandby(); }

void DeviceProviderProxy::LeaveStandby() { m_pDeviceProvider->LeaveStandby(); }

void DeviceProviderProxy::InitOnce() {
  static bool isRunningOnWine = Util::IsRunningOnWine();

  // Log ourselves here to show that we're proxied.
  Util::DriverLog("PlayStation VR2 Toolkit - v{}.{}.{} [{}]", DRIVER_VERSION_MAJOR, DRIVER_VERSION_MINOR, DRIVER_VERSION_PATCH, DRIVER_VERSION_BRANCH);
#if DRIVER_IS_PRERELEASE
  Util::DriverLog("You are using a pre-release build of PlayStation VR2 Toolkit, please report any issues that may occur to the developers!");
#elif DRIVER_IS_EXPERIMENTAL
  Util::DriverLog("You are using an experimental build of PlayStation VR2 Toolkit, please report any issues that may occur to the developers!");
#endif

  if (isRunningOnWine) {
    Util::DriverLog("PlayStation VR2 Toolkit has detected itself running on Wine, compatibility patches will be applied.");
  }

  InitPatches();
  InitSystems();
}

void DeviceProviderProxy::InitPatches() {
  static HmdDriverLoader *pHmdDriverLoader = HmdDriverLoader::Instance();

  // Remove app manifest check for update paused.
  INSTALL_STUB(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x12E8B0)); // CheckAppManifest (seems to be some static helper)

  AstonManagerHooks::InstallHooks();
  CaesarManagerHooks::InstallHooks();
  CaesarUsbThread::InstallHooks();
  ConfigManagerHooks::InstallHooks();
  HmdDeviceHooks::InstallHooks();
  IrTrackerHooks::InstallHooks();
  LibpadHooks::InstallHooks();
  RelocalizerThreadHooks::InstallHooks();
  SenseDeviceHooks::InstallHooks();
  ShareManagerHooks::InstallHooks();
  UsbThreadHooks::InstallHooks();
  VrDialogManagerHooks::InstallHooks();
}

void DeviceProviderProxy::InitSystems() {
  TriggerEffectManager::Instance()->Initialize();
  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_ENHANCED_HAPTICS, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE)) {
    SenseController::Initialize();
  }
}

} // namespace psvr2_toolkit
