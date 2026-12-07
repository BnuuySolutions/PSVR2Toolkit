#pragma once

#include <openvr_driver.h>

namespace psvr2_toolkit {

class CompositorPlugin : public vr::IVRCompositorPluginProvider {
public:
  static CompositorPlugin *Instance();

  /** IVRCompositorPluginProvider **/

  vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override;
  void Cleanup() override;
  const char *const *GetInterfaceVersions() override { return vr::k_InterfaceVersions; }
  void *GetComponent(const char *pchComponentNameAndVersion) override { return nullptr; } // not used

private:
  static CompositorPlugin *m_pInstance;
};

} // namespace psvr2_toolkit
