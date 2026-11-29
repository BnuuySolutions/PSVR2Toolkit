#include <windows.h>

int main(int argc, char *argv[]) {
  DWORD threadId = strtoul(argv[1], NULL, 10); // Thread ID inside the process
  HMODULE hModule = LoadLibraryExW(L"psvr2_toolkit_vrs.dll", NULL, DONT_RESOLVE_DLL_REFERENCES); // TEMP
  HOOKPROC hookProc = (HOOKPROC)GetProcAddress(hModule, "HookProc");
  HHOOK hook = SetWindowsHookExW(WH_GETMESSAGE, hookProc, hModule, threadId);
  PostThreadMessage(threadId, WM_USER + 727, 0, (LPARAM)hook);
  return 0;
}
