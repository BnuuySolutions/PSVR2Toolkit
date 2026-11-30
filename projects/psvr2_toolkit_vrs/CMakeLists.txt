add_library(psvr2_toolkit_vrs SHARED
  dllmain.cpp
  vr_client_loader.h
  vr_client_loader.cpp
)
target_link_libraries(psvr2_toolkit_vrs PRIVATE shlwapi)
set_target_properties(psvr2_toolkit_vrs PROPERTIES OUTPUT_NAME vrclient_x64)
