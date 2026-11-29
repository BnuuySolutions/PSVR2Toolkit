#include <windows.h>
#include <wchar.h>

// Temporary until we have actual DFR hooking code.
BOOL RealDllMain(void) {
  wchar_t path[MAX_PATH];
  GetModuleFileNameW(NULL, path, MAX_PATH);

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

  return FALSE;
}

FARPROC HmdSystemFactory_orig = 0;
FARPROC VRClientCoreFactory_orig = 0;
FARPROC xrNegotiateLoaderRuntimeInterface_orig = 0;

void HmdSystemFactory_new(void);
void VRClientCoreFactory_new(void);
void xrNegotiateLoaderRuntimeInterface_new(void);

BOOL DllInit(void) {
  // TEMP
  HMODULE hModule = LoadLibraryExW(L"vrclient_x64_orig.dll", NULL, LOAD_WITH_ALTERED_SEARCH_PATH);
  if (!hModule) {
    return FALSE;
  }

  HmdSystemFactory_orig = GetProcAddress(hModule, "HmdSystemFactory");
  VRClientCoreFactory_orig = GetProcAddress(hModule, "VRClientCoreFactory");
  xrNegotiateLoaderRuntimeInterface_orig = GetProcAddress(hModule, "xrNegotiateLoaderRuntimeInterface");

  return TRUE;
}

BOOL APIENTRY DllMain(HMODULE hModule, DWORD dwReason, LPVOID lpReserved) {
  if (dwReason == DLL_PROCESS_ATTACH) {
    if (!DllInit()) {
      MessageBoxW(NULL, L"DLL initialization failed.", L"PlayStation VR2 Toolkit", MB_ICONERROR | MB_OK);

      return FALSE;
    }

    return RealDllMain();
  }

  return TRUE;
}
