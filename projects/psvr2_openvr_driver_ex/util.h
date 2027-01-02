#pragma once

#include "config.h"

#include <windows.h>
#include <tlhelp32.h>
#include <psapi.h>
#include <stdarg.h>
#include <stdio.h>
#include <openvr_driver.h>

#include <format>
#include <iostream>

namespace psvr2_toolkit {

class Util {
private:
  static bool MaskCompare(PVOID pBuffer, LPCSTR lpPattern, LPCSTR lpMask) {
    for (auto value = static_cast<PBYTE>(pBuffer); *lpMask; ++lpPattern, ++lpMask, ++value) {
      if (*lpMask == 'x' && *reinterpret_cast<LPCBYTE>(lpPattern) != *value) {
        return false;
      }
    }

    return true;
  }

public:
  static bool StartsWith(const char *a, const char *b) { return strncmp(a, b, strlen(b)) == 0; }

  static bool IsRunningOnWine() {
#if !MOCK_IS_RUNNING_ON_WINE
    HMODULE hModule = GetModuleHandleW(L"ntdll.dll");
    if (!hModule) {
      return false;
    }
    return GetProcAddress(hModule, "wine_get_version") != nullptr;
#else
    return true;
#endif
  }

  static bool IsProcessRunning(DWORD dwProcessId) {
    HANDLE hSnapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (hSnapshot == INVALID_HANDLE_VALUE) {
      return false;
    }

    PROCESSENTRY32W pe;
    pe.dwSize = sizeof(pe);

    if (Process32FirstW(hSnapshot, &pe)) {
      do {
        if (pe.th32ProcessID == dwProcessId) {
          CloseHandle(hSnapshot);
          return true;
        }
      } while (Process32NextW(hSnapshot, &pe));
    }

    CloseHandle(hSnapshot);
    return false;
  }

  template <typename... Args> static void DriverLog(const char *format, const Args &...args) {
    std::string message = std::vformat(std::string_view(format), std::make_format_args(args...));
    vr::VRDriverLog()->Log(message.c_str());
  }

  static std::string WideStringToUTF8(const std::wstring &wideStr) {
    if (wideStr.empty()) {
      return std::string();
    }
    int sizeNeeded = WideCharToMultiByte(CP_UTF8, 0, wideStr.data(), (int)wideStr.size(), NULL, 0, NULL, NULL);
    std::string utf8Str(sizeNeeded, 0);
    WideCharToMultiByte(CP_UTF8, 0, wideStr.data(), (int)wideStr.size(), &utf8Str[0], sizeNeeded, NULL, NULL);
    return utf8Str;
  }

  static PBYTE FindPattern(PVOID pBase, DWORD dwSize, LPCSTR lpPattern, LPCSTR lpMask) {
    dwSize -= static_cast<DWORD>(strlen(lpMask));

    for (auto i = 0UL; i < dwSize; ++i) {
      auto pAddress = static_cast<PBYTE>(pBase) + i;

      if (MaskCompare(pAddress, lpPattern, lpMask)) {
        return pAddress;
      }
    }

    return NULL;
  }

  static PBYTE FindPattern(HMODULE hModule, LPCSTR lpPattern, LPCSTR lpMask) {
    MODULEINFO info{};
    GetModuleInformation(GetCurrentProcess(), hModule, &info, sizeof(info));

    return FindPattern(info.lpBaseOfDll, info.SizeOfImage, lpPattern, lpMask);
  }
};

} // namespace psvr2_toolkit
