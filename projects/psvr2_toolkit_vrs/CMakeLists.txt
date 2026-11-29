add_library(psvr2_toolkit_vrs SHARED
  dllmain.cpp
)
set_target_properties(psvr2_toolkit_vrs PROPERTIES
  OUTPUT_NAME vrclient_x64
)
