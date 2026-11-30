# Required for the DLL (vrclient_x64.dll) proxy.
enable_language(ASM_MASM)

add_library(psvr2_toolkit_vrs SHARED
  dllmain.c
  vrclient_x64.asm
  vrclient_x64.def
)
target_link_libraries(psvr2_toolkit_vrs PRIVATE shlwapi)
set_target_properties(psvr2_toolkit_vrs PROPERTIES OUTPUT_NAME vrclient_x64)
