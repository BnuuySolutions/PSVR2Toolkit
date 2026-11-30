#pragma once

#include <windows.h>

#include <cstdint>

namespace psvr2_toolkit {

class VrClientLoader {
public:
  VrClientLoader();

  static VrClientLoader *Instance();

  uintptr_t GetBaseAddress();

  void *(*pfnHmdSystemFactory)(const char *pInterfaceName, int *pReturnCode);
  void *(*pfnVRClientCoreFactory)(const char *pInterfaceName, int *pReturnCode);
  int (*pfnxrNegotiateLoaderRuntimeInterface)(const void *info, void *request);

private:
  static VrClientLoader *m_pInstance;

  HMODULE m_hModule;

  bool LoadVrClientDll();
  bool GetVrClientDllPath(wchar_t *pszHmdDllPath);
};

} // namespace psvr2_toolkit
