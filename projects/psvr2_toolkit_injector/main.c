#include <windows.h>

int main(int argc, char *argv[]) {
  DWORD threadId = strtoul(argv[1], NULL, 10); // Thread ID inside the process
  HMODULE hModule = LoadLibraryExW(L"psvr2_toolkit_vrs.dll", NULL, DONT_RESOLVE_DLL_REFERENCES); // TEMP
  HOOKPROC hookProc = (HOOKPROC)GetProcAddress(hModule, "dummy_debug_proc");
  HHOOK hook = SetWindowsHookExW(WH_GETMESSAGE, hookProc, hModule, threadId);
  for (int i = 0; i < 10; i++) {
    Sleep(500);
    PostThreadMessage(threadId, WM_USER + 432, 0, (LPARAM)hook);
  }
  return 0;
}
