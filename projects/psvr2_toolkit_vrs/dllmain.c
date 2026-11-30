#include <windows.h>
#include <shlwapi.h>
#include <wchar.h>

BOOL EndsWithIgnoreCase(const wchar_t *str, const wchar_t *suffix) {
  size_t strLen = wcslen(str);
  size_t suffixLen = wcslen(suffix);

  return strLen >= suffixLen && _wcsicmp(str + strLen - suffixLen, suffix) == 0;
}

// Temporary until we have actual DFR hooking code.
BOOL RealDllMain(void) {
  wchar_t path[MAX_PATH];
  GetModuleFileNameW(NULL, path, MAX_PATH);

  if (EndsWithIgnoreCase(path, L"steam.exe") ||
      EndsWithIgnoreCase(path, L"vrstartup.exe") ||
      EndsWithIgnoreCase(path, L"vrcompositor.exe") ||
      EndsWithIgnoreCase(path, L"vrdashboard.exe") ||
      EndsWithIgnoreCase(path, L"vrwebhelper.exe"))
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

  return TRUE;
}

FARPROC HmdSystemFactory_orig = 0;
FARPROC VRClientCoreFactory_orig = 0;
FARPROC xrNegotiateLoaderRuntimeInterface_orig = 0;

void HmdSystemFactory_new(void);
void VRClientCoreFactory_new(void);
void xrNegotiateLoaderRuntimeInterface_new(void);

extern IMAGE_DOS_HEADER __ImageBase;

BOOL DllInit(void) {
  wchar_t pszVrClientX64DllPath[MAX_PATH] = {0};
  wchar_t pszPath[MAX_PATH] = {0};
  DWORD dwLength = GetModuleFileNameW((HINSTANCE)&__ImageBase, pszPath, MAX_PATH);
  if (dwLength > 0 && dwLength < MAX_PATH) {
    if (PathRemoveFileSpecW(pszPath)) {
      if (!PathCombineW(pszVrClientX64DllPath, pszPath, L"vrclient_x64_orig.dll")) {
        return FALSE;
      }
    }
  }
  HMODULE hModule = LoadLibraryW(pszVrClientX64DllPath);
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
