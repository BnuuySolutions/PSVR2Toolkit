#include <windows.h>
#include <wchar.h>

int main(int argc, char *argv[]) {
  DWORD threadId = wcstol(argv[1], NULL, 10);
  HMODULE dll = LoadLibraryW(L"psvr2_toolkit_vrs.dll"); // TEMP

  HOOKPROC hookProc = (HOOKPROC)GetProcAddress(dll, "HookProc");

  HHOOK hook = SetWindowsHookExW(
    WH_GETMESSAGE,
    hookProc,
    dll,
    threadId
  );

  return 0;
}
