#include "compositor_plugin.h"
#include "utils/hook_lib.h"
#include "util.h"

namespace psvr2_toolkit {

CompositorPlugin *CompositorPlugin::m_pInstance = nullptr;

CompositorPlugin *CompositorPlugin::Instance() {
  if (!m_pInstance) {
    m_pInstance = new CompositorPlugin;
  }

  return m_pInstance;
}

// TEMP
void InstallHooks(HMODULE hModule) {
  // Sigscan example:
  // auto pAddress = Util::FindPattern(hModule, "\x00\x00", "xx");
}

vr::EVRInitError CompositorPlugin::Init(vr::IVRDriverContext *pDriverContext) {
  VR_INIT_COMPOSITOR_DRIVER_CONTEXT(pDriverContext);

  Util::DriverLog("Hello world from PlayStation VR2 Toolkit compositor plugin!");

  InstallHooks(GetModuleHandleW(0));

  return vr::VRInitError_None;
}

void CompositorPlugin::Cleanup() {
  // ...
}

} // namespace psvr2_toolkit
