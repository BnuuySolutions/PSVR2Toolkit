#include <windows.h>
#include <wchar.h>

#include "vr_client_loader.h"

using namespace psvr2_toolkit;

extern "C" __declspec(dllexport) void *HmdSystemFactory(const char *pInterfaceName, int *pReturnCode) {
  static VrClientLoader *pVrClientLoader = VrClientLoader::Instance();

  if (!pVrClientLoader->GetBaseAddress()) {
    return nullptr;
  }

  return pVrClientLoader->pfnHmdSystemFactory(pInterfaceName, pReturnCode);
}

extern "C" __declspec(dllexport) void *VRClientCoreFactory(const char *pInterfaceName, int *pReturnCode) {
  static VrClientLoader *pVrClientLoader = VrClientLoader::Instance();

  if (!pVrClientLoader->GetBaseAddress()) {
    return nullptr;
  }

  return pVrClientLoader->pfnVRClientCoreFactory(pInterfaceName, pReturnCode);
}

extern "C" __declspec(dllexport) int xrNegotiateLoaderRuntimeInterface(const void *info, void *request) {
  static VrClientLoader *pVrClientLoader = VrClientLoader::Instance();

  if (!pVrClientLoader->GetBaseAddress()) {
    return 0;
  }

  return pVrClientLoader->pfnxrNegotiateLoaderRuntimeInterface(info, request);
}

BOOL EndsWithIgnoreCase(const wchar_t *str, const wchar_t *suffix) {
  size_t strLen = wcslen(str);
  size_t suffixLen = wcslen(suffix);

  return strLen >= suffixLen && _wcsicmp(str + strLen - suffixLen, suffix) == 0;
}

BOOL APIENTRY DllMain(HMODULE hModule, DWORD dwReason, LPVOID lpReserved) {
  if (dwReason == DLL_PROCESS_ATTACH) {
    wchar_t path[MAX_PATH];
    GetModuleFileNameW(NULL, path, MAX_PATH);

    if (EndsWithIgnoreCase(path, L"steam.exe") ||
        EndsWithIgnoreCase(path, L"vrstartup.exe") ||
        EndsWithIgnoreCase(path, L"vrcompositor.exe") ||
        EndsWithIgnoreCase(path, L"vrdashboard.exe") ||
        EndsWithIgnoreCase(path, L"vrwebhelper.exe") ||
        EndsWithIgnoreCase(path, L"steamwebhelper.exe"))
    {
      // blacklist
      return TRUE;
    }

    wchar_t *name = wcsrchr(path, L'\\');
    if (name != NULL) {
      name++;
    } else {
      name = path;
    }

    wchar_t message[MAX_PATH + 100];
    swprintf(message,
             sizeof(message) / sizeof(message[0]),
             L"Hello world from psvr2_toolkit_vrs, I'm running inside %ls!",
             name);

    MessageBoxW(NULL, message, L"[TEMP] PlayStation VR2 Toolkit", MB_OK);
  }

  return TRUE;
}
