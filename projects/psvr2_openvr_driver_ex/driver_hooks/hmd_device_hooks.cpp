#include "driver_interface/caesar_manager.h"
#include "driver_interface/config_manager.h"
#include "share_manager.h"

#include "../common/util.h"
#include "../driver_proxy/driver_host_proxy.h"
#include "hmd2_gaze.h"
#include "hmd_device_camera.h"
#include "hmd_device_hooks.h"
#include "hmd_driver_loader.h"
#include "../misc/hook_lib.h"
#include "openvr_driver.h"
#include "../misc/driver_settings.h"
#include "../misc/hmd_math.h"
#include "../misc/util.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace psvr2_toolkit {

vr::VRInputComponentHandle_t eyeTrackingComponent = vr::k_ulInvalidInputComponentHandle;
int64_t currentBrightness;
float currentPreferredRefreshRate = 0.0f;

static void UpdateDisplayTimingProperties(vr::PropertyContainerHandle_t ulPropertyContainer) {
  vr::ETrackedPropertyError err = vr::TrackedProp_Success;
  float displayFreq = vr::VRProperties()->GetFloatProperty(ulPropertyContainer, vr::Prop_DisplayFrequency_Float, &err);
  if (err != vr::TrackedProp_Success || displayFreq <= 0.0f) {
    return;
  }

  // Original values: 90Hz (0.00136 / 0.01030) and 120Hz (0.00102 / 0.00773)
  //   VsyncToPhotons  = 0.1224 / fps
  //   PhotonsToVblank = (2040 / 2200) / fps (panel vActive / vTotal)
  constexpr float kVsyncToPhotonsRatio = 0.1224f;
  constexpr float kPhotonsToVblankRatio = 2040.0f / 2200.0f;

  float vsyncToPhotons = kVsyncToPhotonsRatio / displayFreq;
  float photonsToVblank = kPhotonsToVblankRatio / displayFreq;

  vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_SecondsFromVsyncToPhotons_Float, vsyncToPhotons);
  vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_SecondsFromPhotonsToVblank_Float, photonsToVblank);

  Util::DriverLog("Updated display timing for {:.2f}Hz: VsyncToPhotons={:.6f}, PhotonsToVblank={:.6f}", displayFreq, vsyncToPhotons, photonsToVblank);
}

vr::EVRInitError (*sie__psvr2__HmdDevice__Activate)(void *, uint32_t) = nullptr;
vr::EVRInitError sie__psvr2__HmdDevice__ActivateHook(void *thisptr, uint32_t unObjectId) {
  vr::EVRInitError result = sie__psvr2__HmdDevice__Activate(thisptr, unObjectId);
  vr::PropertyContainerHandle_t ulPropertyContainer = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

  DriverHostProxy::Instance()->SetDevice(DeviceType::HMD, ulPropertyContainer, unObjectId);

  // Sony driver only defines the standard hidden area mesh.
  // OpenVR and OpenXR applications can ask for other types
  // and may end up with broken rendering in some cases
  // (like Unity 6.2+ apps with post processing on).
  // Thanks to Checkerboard for spotting this!
  if (result == vr::VRInitError_None) {
    vr::CVRHiddenAreaHelpers hamHelpers(vr::VRPropertiesRaw());

    for (int e = 0; e < 2; ++e) {
      vr::EVREye eye = static_cast<vr::EVREye>(e);
      vr::ETrackedPropertyError err;

      if (DriverSettings::GetBool(STEAMVR_SETTINGS_DISABLE_HIDDEN_AREA_MESH, SETTING_DISABLE_HIDDEN_AREA_MESH_DEFAULT_VALUE)) {
        hamHelpers.SetHiddenArea(eye, vr::k_eHiddenAreaMesh_Standard, nullptr, 0);
        hamHelpers.SetHiddenArea(eye, vr::k_eHiddenAreaMesh_Inverse, nullptr, 0);
        hamHelpers.SetHiddenArea(eye, vr::k_eHiddenAreaMesh_LineLoop, nullptr, 0);

        continue;
      }

      uint32_t vertCount = hamHelpers.GetHiddenArea(eye, vr::k_eHiddenAreaMesh_Standard, nullptr, 0, &err);

      if (vertCount > 0) {
        std::vector<vr::HmdVector2_t> standardVerts(vertCount);
        hamHelpers.GetHiddenArea(eye, vr::k_eHiddenAreaMesh_Standard, standardVerts.data(), vertCount, &err);

        std::vector<vr::HmdVector2_t> perimeter = HmdMath::ExtractInnerHAMPerimeter(standardVerts);

        if (perimeter.size() > 2) {
          // Triangle Fan from optical center
          std::vector<vr::HmdVector2_t> inverseVerts;
          inverseVerts.reserve(perimeter.size() * 3);

          vr::HmdVector2_t center = {0.5f, 0.5f};

          for (size_t i = 0; i < perimeter.size() - 1; ++i) {
            inverseVerts.push_back(center);
            inverseVerts.push_back(perimeter[i]);
            inverseVerts.push_back(perimeter[i + 1]);
          }

          hamHelpers.SetHiddenArea(eye, vr::k_eHiddenAreaMesh_Inverse, inverseVerts.data(), static_cast<uint32_t>(inverseVerts.size()));

          // vrcompositor crashes if these are slightly out of bounds
          for (auto &p : perimeter) {
            p.v[0] = std::clamp(p.v[0], 0.0001f, 0.9999f);
            p.v[1] = std::clamp(p.v[1], 0.0001f, 0.9999f);
          }
          hamHelpers.SetHiddenArea(eye, vr::k_eHiddenAreaMesh_LineLoop, perimeter.data(), static_cast<uint32_t>(perimeter.size()));
        }
      }
    }
  }

  // Tell SteamVR we want the chaperone visibility disabled if we're actually disabling the chaperone.
  if (DriverSettings::GetBool(STEAMVR_SETTINGS_DISABLE_CHAPERONE, SETTING_DISABLE_CHAPERONE_DEFAULT_VALUE)) {
    vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_DriverProvidedChaperoneVisibility_Bool, false);
  }

  // Tell SteamVR to allow runtime framerate changes.
  // SteamVR does not allow this feature on AMD GPUs, so this is NVIDIA-only currently.
  vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_DisplaySupportsRuntimeFramerateChange_Bool, true);

  UpdateDisplayTimingProperties(ulPropertyContainer);

  // Tell SteamVR to allow night mode setting.
  vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_DisplayAllowNightMode_Bool, true);

  // Tell SteamVR we support brightness controls.
  vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_DisplaySupportsAnalogGain_Bool, true);
  vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_DisplayMinAnalogGain_Float, 0.0f);
  vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_DisplayMaxAnalogGain_Float, 1.0f);

  // Fill in brightness from PSVR2 config to SteamVR settings key.
  // Also, "analogGain" is stored as a gamma corrected value.
  ShareManager::GetInstance()->GetIntConfig(SC_ScreenBrightness, &currentBrightness);
  vr::VRSettings()->SetFloat(vr::k_pch_SteamVR_Section, "analogGain", powf(static_cast<float>(currentBrightness) / 31.0f, 2.2f));
  currentPreferredRefreshRate = vr::VRSettings()->GetFloat(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_PreferredRefreshRate);

  // Set event handler for when brightness ("analogGain") or display frequency changes.
  DriverHostProxy::Instance()->AddEventHandler([](vr::VREvent_t *event) {
    if (event->eventType == vr::EVREventType::VREvent_SteamVRSectionSettingChanged) {
      float currentFloatBrightness = powf(vr::VRSettings()->GetFloat(vr::k_pch_SteamVR_Section, "analogGain"), 1 / 2.2f);
      if (static_cast<int64_t>(ceilf(currentFloatBrightness * 31.0f)) != currentBrightness) {
        currentBrightness = static_cast<int64_t>(ceilf(currentFloatBrightness * 31.0f));
        ShareManager::GetInstance()->SetIntConfig(SC_ScreenBrightness, &currentBrightness);
      }

      // Mute display on refresh rate settings change. VREvent_PropertyChanged fires after the change, so we can't put this there.
      float preferredRefreshRate = vr::VRSettings()->GetFloat(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_PreferredRefreshRate);
      if (preferredRefreshRate > 0.0f && fabsf(preferredRefreshRate - currentPreferredRefreshRate) > 0.01f) {
        currentPreferredRefreshRate = preferredRefreshRate;
        CaesarManager *caesarManager = CaesarManager::getSingleton();
        if (caesarManager && caesarManager->imuStatusThread) {
          uint16_t muteMs = 250;
          caesarManager->imuStatusThread->ControlCommand(true, 0x27, &muteMs, sizeof(muteMs), 0, 0, 1, 100);
        }
      }
    } else if (event->eventType == vr::EVREventType::VREvent_PropertyChanged &&
               event->data.property.prop == vr::Prop_DisplayFrequency_Float &&
               DriverHostProxy::Instance()->GetDeviceType(event->data.property.container) == DeviceType::HMD) {
      UpdateDisplayTimingProperties(event->data.property.container);
    }
  });

  bool enableCamera = vr::VRSettings()->GetBool(vr::k_pch_Camera_Section, vr::k_pch_Camera_EnableCamera_Bool);

  if (!Util::IsRunningOnWine() || enableCamera) {
    HmdDeviceCamera *pHmdDeviceCamera = HmdDeviceCamera::Instance();
    pHmdDeviceCamera->LoadCalibration();

    vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_AllowCameraToggle_Bool, true);
    vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_HasCamera_Bool, true);
    vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_HasCameraComponent_Bool, true);
    vr::VRProperties()->SetInt32Property(ulPropertyContainer, vr::Prop_NumCameras_Int32, 2); // ?

    // Required to make camera work...
    vr::VRProperties()->SetUint64Property(ulPropertyContainer, vr::Prop_FPGAVersion_Uint64, 0x104);
    vr::VRProperties()->SetUint64Property(ulPropertyContainer, vr::Prop_FirmwareVersion_Uint64, 0x56456BA0);
    vr::VRProperties()->SetUint64Property(ulPropertyContainer, vr::Prop_CameraFirmwareVersion_Uint64, 0x200040049);

    vr::HmdMatrix34_t cameraToHeadTransforms[2]{};

    ShareManager *pShareManager = ShareManager::GetInstance();
    ConfigManager *pConfigManager = ConfigManager::getSingleton();
    if (pShareManager && pConfigManager) {
      uint8_t d0cBuffer[0x800] = {0};
      uint32_t counter = 0;
      pShareManager->ReadCalib_0xd0c(d0cBuffer, &counter);

      if (counter > 0) {
        float *r0_raw = reinterpret_cast<float *>(d0cBuffer + 0x6f0);
        float *r1_raw = reinterpret_cast<float *>(d0cBuffer + 0x7dc);

        const CameraConfig *cam0Cfg = pConfigManager->getCameraConfig(0);
        const CameraConfig *cam1Cfg = pConfigManager->getCameraConfig(1);

        const float radX = static_cast<float>(-14.5f * std::numbers::pi / 180.0f);
        const float cosX = std::cos(radX);
        const float sinX = std::sin(radX);
        const float rx15[9] = {1.0f, 0.0f, 0.0f, 0.0f, cosX, -sinX, 0.0f, sinX, cosX};

        auto applyPitchAndOffset = [&](const float *r_raw, const float offset[3], const float *rotation, vr::HmdMatrix34_t &outTransform) {
          for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
              outTransform.m[i][j] = rotation[i * 3 + 0] * r_raw[0 * 3 + j] + rotation[i * 3 + 1] * r_raw[1 * 3 + j] + rotation[i * 3 + 2] * r_raw[2 * 3 + j];
            }
            outTransform.m[i][3] = offset[i];
          }
        };

        applyPitchAndOffset(r0_raw, cam0Cfg->position, rx15, cameraToHeadTransforms[0]);
        applyPitchAndOffset(r1_raw, cam1Cfg->position, rx15, cameraToHeadTransforms[1]);
      }
    }

    vr::VRProperties()->SetProperty(ulPropertyContainer, vr::Prop_CameraToHeadTransform_Matrix34, &cameraToHeadTransforms, sizeof(vr::HmdMatrix34_t),
                                    vr::k_unHmdMatrix34PropertyTag);
    vr::VRProperties()->SetProperty(ulPropertyContainer, vr::Prop_CameraToHeadTransforms_Matrix34_Array, &cameraToHeadTransforms, sizeof(vr::HmdMatrix34_t) * 2,
                                    vr::k_unHmdMatrix34PropertyTag);

    vr::VRProperties()->SetInt32Property(ulPropertyContainer, vr::Prop_CameraFrameLayout_Int32,
                                         vr::EVRTrackedCameraFrameLayout_Stereo | vr::EVRTrackedCameraFrameLayout_HorizontalLayout);
    vr::VRProperties()->SetInt32Property(ulPropertyContainer, vr::Prop_CameraStreamFormat_Int32, vr::CVS_FORMAT_NV12);

    vr::EVRDistortionFunctionType cameraDistortionFunction[2] = {vr::VRDistortionFunctionType_Extended_FTheta, vr::VRDistortionFunctionType_Extended_FTheta};

    vr::VRProperties()->SetProperty(ulPropertyContainer, vr::Prop_CameraDistortionFunction_Int32_Array, &cameraDistortionFunction,
                                    sizeof(cameraDistortionFunction), vr::k_unInt32PropertyTag);

    double cameraDistortionCoeffs[4][vr::k_unMaxDistortionFunctionParameters];
    memcpy(cameraDistortionCoeffs, pHmdDeviceCamera->fittedCoefficients, sizeof(pHmdDeviceCamera->fittedCoefficients));
    vr::VRProperties()->SetProperty(ulPropertyContainer, vr::Prop_CameraDistortionCoefficients_Float_Array, cameraDistortionCoeffs,
                                    sizeof(cameraDistortionCoeffs), vr::k_unFloatPropertyTag);

    vr::HmdVector4_t whiteBalance[2] = {{1.0f, 1.0f, 1.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}};
    vr::VRProperties()->SetProperty(ulPropertyContainer, vr::Prop_CameraWhiteBalance_Vector4_Array, whiteBalance, sizeof(whiteBalance),
                                    vr::k_unHmdVector4PropertyTag);

    vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_CameraExposureTime_Float, 1.0f / 59.94f);
    vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_CameraGlobalGain_Float, 1.0f);

    vr::EVRInitError eError;
    pHmdDeviceCamera->pVRBlockQueue = (vr::IVRBlockQueue *)vr::VRDriverContext()->GetGenericInterface(vr::IVRBlockQueue_Version, &eError);
    vr::IVRPaths *pVRPaths = (vr::IVRPaths *)vr::VRDriverContext()->GetGenericInterface(vr::IVRPaths_Version, &eError);

    pHmdDeviceCamera->pVRBlockQueue->Create(&pHmdDeviceCamera->blockQueueHandle, "/lighthouse/camera/raw_frames", frameDataSize, 512, 8);

    int32_t width = IMAGE_WIDTH * 2;
    vr::WritePathProperty(pVRPaths, pHmdDeviceCamera->blockQueueHandle, "/width", width);

    int32_t height = IMAGE_HEIGHT;
    vr::WritePathProperty(pVRPaths, pHmdDeviceCamera->blockQueueHandle, "/height", height);

    int32_t format = vr::CVS_FORMAT_NV12;
    vr::WritePathProperty(pVRPaths, pHmdDeviceCamera->blockQueueHandle, "/format", format);
  }

  // Tell SteamVR our dashboard scale.
  vr::VRProperties()->SetFloatProperty(ulPropertyContainer, vr::Prop_DashboardScale_Float, .9f);

  vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_SupportsXrEyeGazeInteraction_Bool, true);

  if (vr::VRDriverInput()) {
    vr::EVRInputError result = (vr::VRDriverInput())->CreateEyeTrackingComponent(ulPropertyContainer, "/eyetracking", &eyeTrackingComponent);
    if (result != vr::VRInputError_None) {
      vr::VRDriverLog()->Log("Failed to create eye tracking component.");
    }
  } else {
    vr::VRDriverLog()->Log("Failed to get driver input interface. Are you on the latest version of SteamVR?");
  }

  return result;
}

void (*sie__psvr2__HmdDevice__Deactivate)(void *) = nullptr;
void sie__psvr2__HmdDevice__DeactivateHook(void *thisptr) { sie__psvr2__HmdDevice__Deactivate(thisptr); }

static void sie__psvr2__ServerDriver__CheckRefreshRateHook(void *thisptr, const char *caller, bool *outEdidChanged) {
  float freq = vr::VRSettings()->GetFloat(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_PreferredRefreshRate);
  *reinterpret_cast<float *>(reinterpret_cast<uint8_t *>(thisptr) + 0x88) = (freq > 0.0f) ? freq : 90.0f;

  bool edidChanged = false;
  CaesarManager *caesarManager = CaesarManager::getSingleton();
  if (caesarManager) {
    CaesarManager::EdidType edidType = CaesarManager::EDID_TYPE_90HZ_120HZ;
    caesarManager->getEdidType(&edidType);
    if (edidType == CaesarManager::EDID_TYPE_90HZ_ONLY) {
      int ret = caesarManager->setEdidType(CaesarManager::EDID_TYPE_90HZ_120HZ);
      Util::DriverLog("Switching headset from EDID_TYPE_90HZ_ONLY to EDID_TYPE_90HZ_120HZ (ret: {})", ret);
      Sleep(1000);
      edidChanged = true;
    }
  }

  if (outEdidChanged) {
    *outEdidChanged = edidChanged;
  }
}

void *(*sie__psvr2__HmdDevice__GetComponent)(void *, char *) = nullptr;
void *sie__psvr2__HmdDevice__GetComponentHook(void *thisptr, char *pchComponentNameAndVersion) {
  bool enableCamera = vr::VRSettings()->GetBool(vr::k_pch_Camera_Section, vr::k_pch_Camera_EnableCamera_Bool);

  if (!Util::IsRunningOnWine() || enableCamera) {
    if (strcmp(pchComponentNameAndVersion, vr::IVRCameraComponent_Version) == 0) {
      HmdDeviceCamera *pHmdDeviceCamera = HmdDeviceCamera::Instance();
      return pHmdDeviceCamera;
    }
  }

  return sie__psvr2__HmdDevice__GetComponent(thisptr, pchComponentNameAndVersion);
}

// This is intended for developers or those looking to do lens modifications.
#ifdef USE_CUSTOM_DISTORTION_HOOKS

void sie__psvr2__HmdDevice__GetProjectionRawHook(void *thisptr, vr::EVREye eEye, float *pfLeft, float *pfRight, float *pfTop, float *pfBottom) {
  *pfLeft = -1.0;
  *pfRight = 1.0;
  *pfTop = -1.0;
  *pfBottom = 1.0;
}

vr::DistortionCoordinates_t *sie__psvr2__HmdDevice__ComputeDistortionHook(void *thisptr, vr::DistortionCoordinates_t *coordinates, vr::EVREye eEye, float fU,
                                                                          float fV) {
  coordinates->rfBlue[0] = fU;
  coordinates->rfBlue[1] = fV;
  coordinates->rfGreen[0] = fU;
  coordinates->rfGreen[1] = fV;
  coordinates->rfRed[0] = fU;
  coordinates->rfRed[1] = fV;
  return coordinates;
}

#endif

void HmdDeviceHooks::UpdateGaze(void *pData, size_t dwSize) {
  if (eyeTrackingComponent == vr::k_ulInvalidInputComponentHandle) {
    return;
  }

  hmd2_gaze_status_t *pGazeState = reinterpret_cast<hmd2_gaze_status_t *>(pData);
  vr::VREyeTrackingData_t eyeTrackingData{};

  bool valid = pGazeState->wearable.is_gaze_dir_combined_valid;

  eyeTrackingData.bActive = valid;
  eyeTrackingData.bTracked = valid;
  eyeTrackingData.bValid = valid;

  auto &origin = pGazeState->wearable.gaze_origin_combined_mm;
  auto &direction = pGazeState->wearable.gaze_dir_combined_norm;

  eyeTrackingData.vGazeOrigin = vr::HmdVector3_t{-origin.x / 1000.0f, origin.y / 1000.0f, -origin.z / 1000.0f};
  eyeTrackingData.vGazeTarget = vr::HmdVector3_t{-direction.x, direction.y, -direction.z};

  int64_t hmdToHostOffset;

  CaesarManager::getSingleton()->getIMUTimestampOffset(&hmdToHostOffset);

  double timeOffset = ((static_cast<int64_t>(pGazeState->wearable.timestamp) + hmdToHostOffset) - static_cast<int64_t>(GetMicroseconds())) / 1e6;

  (vr::VRDriverInput())->UpdateEyeTrackingComponent(eyeTrackingComponent, &eyeTrackingData, timeOffset);
}

void HmdDeviceHooks::InstallHooks() {
  static HmdDriverLoader *pHmdDriverLoader = HmdDriverLoader::Instance();

  // sie::psvr2::HmdDevice::Activate
  HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x19D1B0), reinterpret_cast<void *>(sie__psvr2__HmdDevice__ActivateHook),
                       reinterpret_cast<void **>(&sie__psvr2__HmdDevice__Activate));

  // sie::psvr2::HmdDevice::Deactivate
  HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x19EBF0), reinterpret_cast<void *>(sie__psvr2__HmdDevice__DeactivateHook),
                       reinterpret_cast<void **>(&sie__psvr2__HmdDevice__Deactivate));

  // sie::psvr2::HmdDevice::GetComponent
  HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x19EC60),
                       reinterpret_cast<void *>(sie__psvr2__HmdDevice__GetComponentHook), reinterpret_cast<void **>(&sie__psvr2__HmdDevice__GetComponent));

  // sie::psvr2::ServerDriver::CheckRefreshRate
  HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1A4390),
                       reinterpret_cast<void *>(sie__psvr2__ServerDriver__CheckRefreshRateHook));

#ifdef USE_CUSTOM_DISTORTION_HOOKS
  // sie::psvr2::HmdDevice::GetProjectionRaw
  HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x19ED60),
                       reinterpret_cast<void *>(sie__psvr2__HmdDevice__GetProjectionRawHook));

  // sie::psvr2::HmdDevice::ComputeDistortion
  HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x19E860),
                       reinterpret_cast<void *>(sie__psvr2__HmdDevice__ComputeDistortionHook));
#endif
}

} // namespace psvr2_toolkit
