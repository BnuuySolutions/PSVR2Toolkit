add_definitions(-DNOMINMAX)

add_library(psvr2_openvr_driver_ex SHARED
  driver_hooks/aston_manager_hooks.cpp
  driver_hooks/caesar_manager_hooks.h
  driver_hooks/caesar_manager_hooks.cpp
  driver_hooks/config_manager_hooks.h
  driver_hooks/config_manager_hooks.cpp
  driver_hooks/hmd_device_hooks.h
  driver_hooks/hmd_device_hooks.cpp
  driver_hooks/ir_tracker_hooks.h
  driver_hooks/ir_tracker_hooks.cpp
  driver_hooks/libpad_hooks.h
  driver_hooks/libpad_hooks.cpp
  driver_hooks/relocalizer_thread_hooks.h
  driver_hooks/relocalizer_thread_hooks.cpp
  driver_hooks/sense_device_hooks.cpp
  driver_hooks/share_manager_hooks.h
  driver_hooks/share_manager_hooks.cpp
  driver_hooks/usb_thread_hooks.h
  driver_hooks/usb_thread_hooks.cpp
  driver_hooks/vr_dialog_manager_hooks.h
  driver_hooks/vr_dialog_manager_hooks.cpp

  driver_interface/aston_context.h
  driver_interface/aston_manager.h
  driver_interface/caesar_manager.h
  driver_interface/config_manager.h

  caesar_usb_thread.cpp
  command_thread.cpp
  device_provider_proxy.cpp
  driver_context_proxy.cpp
  driver_host_proxy.cpp
  hmd_driver_factory.cpp
  hmd_driver_loader.cpp
  hmd_device_camera.cpp
  sense_controller.cpp
  trigger_effect_manager.cpp
  usb_thread_gaze.cpp

  compositor_plugin.h
  compositor_plugin.cpp
)
target_include_directories(psvr2_openvr_driver_ex PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(psvr2_openvr_driver_ex PRIVATE shlwapi hid)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE common libcustomshare libsharemanager)

# Link our external libraries
target_link_libraries(psvr2_openvr_driver_ex PRIVATE PolyHook_2)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE openvr-headers)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE libusb)

# DirectX 11 for GPU compute based BC4 to NV12 conversion
target_link_libraries(psvr2_openvr_driver_ex PRIVATE d3d11)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE d3dcompiler)

set_target_properties(psvr2_openvr_driver_ex PROPERTIES
  OUTPUT_NAME driver_playstation_vr2
)
