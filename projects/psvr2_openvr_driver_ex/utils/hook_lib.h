#pragma once

#include <windows.h>

#include "polyhook2/Detour/NatDetour.hpp"

#define INSTALL_STUB(pTarget) psvr2_toolkit::HookLib::InstallStub(pTarget)
#define INSTALL_STUB_ORIGINAL(pTarget, ppOriginal) psvr2_toolkit::HookLib::InstallStub(pTarget, ppOriginal)

#define INSTALL_STUB_RET0(pTarget) psvr2_toolkit::HookLib::InstallStubRet0(pTarget)
#define INSTALL_STUB_RET0_ORIGINAL(pTarget, ppOriginal) psvr2_toolkit::HookLib::InstallStubRet0(pTarget, ppOriginal)

namespace psvr2_toolkit {

// Provides a thin wrapper around PolyHook 2.0.
class HookLib {
private:
  static void Stub() {}
  static __int64 StubRet0() { return 0; }

public:
  static void InstallHook(void *pTarget, void *pDetour, void **ppOriginal = nullptr) {
    uint64_t original = 0; // Only used if ppOriginal is null.
    PLH::NatDetour *detour = new PLH::NatDetour((uint64_t)pTarget, (uint64_t)pDetour, ppOriginal ? (uint64_t *)ppOriginal : &original);
    detour->hook();
  }

  static void InstallStub(void *pTarget, void **ppOriginal = nullptr) { InstallHook(pTarget, reinterpret_cast<void *>(Stub), ppOriginal); }

  static void InstallStubRet0(void *pTarget, void **ppOriginal = nullptr) { InstallHook(pTarget, reinterpret_cast<void *>(StubRet0), ppOriginal); }

  static bool SetInstructionNOPAtAddress(void *pTarget, size_t length) {
    DWORD oldProtect;
    if (!VirtualProtect(pTarget, length, PAGE_EXECUTE_READWRITE, &oldProtect)) {
      return false;
    }
    memset(pTarget, 0x90, length);
    VirtualProtect(pTarget, length, oldProtect, &oldProtect);
    return true;
  }
};

} // namespace psvr2_toolkit
