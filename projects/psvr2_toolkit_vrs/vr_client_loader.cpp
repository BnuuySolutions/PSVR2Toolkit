#include "vr_client_loader.h"

#include <shlwapi.h>

#define VR_CLIENT_DLL_NAME L"vrclient_x64_orig.dll"

extern "C" IMAGE_DOS_HEADER __ImageBase;

namespace psvr2_toolkit {

// Allows the C++ standard library load the original VR client automatically for us.
class VrClientLoaderInitializer {
public:
  VrClientLoaderInitializer() { VrClientLoader::Instance(); }
};
VrClientLoaderInitializer __initializer;

VrClientLoader *VrClientLoader::m_pInstance = nullptr;

VrClientLoader::VrClientLoader()
    : pfnHmdSystemFactory(nullptr)
    , pfnVRClientCoreFactory(nullptr)
    , pfnxrNegotiateLoaderRuntimeInterface(nullptr)
    , m_hModule(nullptr)
{
  LoadVrClientDll();
}

VrClientLoader *VrClientLoader::Instance() {
  if (!m_pInstance) {
    m_pInstance = new VrClientLoader;
  }

  return m_pInstance;
}

uintptr_t VrClientLoader::GetBaseAddress() { return reinterpret_cast<uintptr_t>(m_hModule); }

bool VrClientLoader::LoadVrClientDll() {
  wchar_t pszHmdDllPath[MAX_PATH] = {0};
  if (GetVrClientDllPath(pszHmdDllPath)) {
    m_hModule = LoadLibraryW(pszHmdDllPath);
    if (m_hModule) {
      pfnHmdSystemFactory = decltype(pfnHmdSystemFactory)(GetProcAddress(m_hModule, "HmdSystemFactory"));
      pfnVRClientCoreFactory = decltype(pfnVRClientCoreFactory)(GetProcAddress(m_hModule, "HmdSystemFactory"));
      pfnxrNegotiateLoaderRuntimeInterface = decltype(pfnxrNegotiateLoaderRuntimeInterface)(GetProcAddress(m_hModule, "xrNegotiateLoaderRuntimeInterface"));
      return true;
    }
  }

  return false;
}

bool VrClientLoader::GetVrClientDllPath(wchar_t *pszHmdDllPath) {
  if (!pszHmdDllPath) {
    return false;
  }

  wchar_t pszPath[MAX_PATH] = {0};
  DWORD dwLength = GetModuleFileNameW(reinterpret_cast<HINSTANCE>(&__ImageBase), pszPath, MAX_PATH);
  if (dwLength > 0 && dwLength < MAX_PATH) {
    if (PathRemoveFileSpecW(pszPath)) {
      if (PathCombineW(pszHmdDllPath, pszPath, VR_CLIENT_DLL_NAME)) {
        return true;
      }
    }
  }

  return false;
}

} // namespace psvr2_toolkit
