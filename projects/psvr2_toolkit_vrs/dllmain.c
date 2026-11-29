#include <windows.h>
#include <wchar.h>

BOOL APIENTRY DllMain(HMODULE hModule, DWORD dwReason, LPVOID lpReserved) {
  // Temporary until we have actual DFR hooking code.
  if (dwReason == DLL_PROCESS_ATTACH) {
    /*wchar_t path[MAX_PATH];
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

    MessageBoxW(NULL, message, L"[TEMP] PlayStation VR2 Toolkit", MB_OK);*/
  }

  return TRUE;
}

__declspec(dllexport) LRESULT CALLBACK HookProc(int code, WPARAM wParam, LPARAM lParam) {
  static BOOL hooked = TRUE;

  if (code >= 0 && lParam) {
    MSG *msg = (MSG *)lParam;

    if (hooked && msg->message == (WM_USER + 727)) {
      DWORD processId = GetCurrentProcessId();
      DWORD threadId = GetCurrentThreadId();
      DWORD owningProcessId = GetProcessIdOfThread(
        OpenThread(THREAD_QUERY_LIMITED_INFORMATION, FALSE, threadId)
      );
      wchar_t message[256];
      swprintf(message,
        sizeof(message) / sizeof(message[0]),
        L"%i %i!",
        processId, threadId, owningProcessId);
      MessageBoxW(NULL, message, L"[TEMP] PlayStation VR2 Toolkit", MB_OK);
      UnhookWindowsHookEx((HHOOK)msg->lParam);
      hooked = FALSE;
    }
  }

  return CallNextHookEx(NULL, code, wParam, lParam);
}
