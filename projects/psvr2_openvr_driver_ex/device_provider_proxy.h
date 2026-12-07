#pragma once

#include <openvr_driver.h>

namespace psvr2_toolkit {

// This is required for getting our compositor plugin into vrcompositor.
class DummyDisplayRedirectDevice : public vr::ITrackedDeviceServerDriver {
public:
  /** ITrackedDeviceServerDriver **/

  vr::EVRInitError Activate(uint32_t unObjectId) override {
    vr::PropertyContainerHandle_t ulPropertyContainer = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);
    vr::VRProperties()->SetStringProperty(ulPropertyContainer, vr::Prop_TrackingSystemName_String, "playstation_vr2"); // NOTE: change this if we ever change driver names.
    vr::VRProperties()->SetStringProperty(ulPropertyContainer, vr::Prop_ManufacturerName_String, "Bnuuy Solutions");
    vr::VRProperties()->SetStringProperty(ulPropertyContainer, vr::Prop_ModelNumber_String, "PlayStation VR2 Toolkit Compositor Plugin");
    vr::VRProperties()->SetBoolProperty(ulPropertyContainer, vr::Prop_NeverTracked_Bool, true);
    return vr::VRInitError_None;
  }
  void Deactivate() override {}
  void EnterStandby() override {}
  void *GetComponent(const char *pchComponentNameAndVersion) override { return nullptr; }
  void DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize) override {
    if (unResponseBufferSize >= 1) {
      pchResponseBuffer[0] = 0;
    }
  }
  vr::DriverPose_t GetPose() override {
    vr::DriverPose_t pose{};
    pose.qWorldFromDriverRotation.w = 1.f;
    pose.qDriverFromHeadRotation.w = 1.f;
    pose.qRotation.w = 1.f;
    pose.poseIsValid = false;
    pose.deviceIsConnected = true;
    pose.result = vr::TrackingResult_Uninitialized;
    return pose;
  }
};

class DeviceProviderProxy : public vr::IServerTrackedDeviceProvider {
public:
  DeviceProviderProxy();

  static DeviceProviderProxy *Instance();

  void SetDeviceProvider(vr::IServerTrackedDeviceProvider *pDeviceProvider);

  /** IServerTrackedDeviceProvider **/

  vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override;
  void Cleanup() override;
  const char *const *GetInterfaceVersions() override;
  void RunFrame() override;
  bool ShouldBlockStandbyMode() override;
  void EnterStandby() override;
  void LeaveStandby() override;

private:
  static DeviceProviderProxy *m_pInstance;

  bool m_initOnce;

  vr::IServerTrackedDeviceProvider *m_pDeviceProvider;

  DummyDisplayRedirectDevice *m_pDisplayRedirectDevice;

  void InitOnce();

  void InitPatches();
  void InitSystems();
};

} // namespace psvr2_toolkit
