add_definitions(-DNOMINMAX)

add_library(psvr2_openvr_driver_ex SHARED
  compositor/compositor_plugin.h
  compositor/compositor_plugin.cpp

  driver_hooks/aston_manager_hooks.h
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
  driver_hooks/sense_device_hooks.h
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

  driver_proxy/device_provider_proxy.h
  driver_proxy/device_provider_proxy.cpp
  driver_proxy/driver_context_proxy.h
  driver_proxy/driver_context_proxy.cpp
  driver_proxy/driver_host_proxy.h
  driver_proxy/driver_host_proxy.cpp

  misc/driver_settings.h
  misc/hmd_math.h
  misc/hmd_types.h
  misc/hook_lib.h
  misc/img_utils.h
  misc/math_helpers.h
  misc/openvr_driver_internal.h
  misc/sense_crc.h
  misc/util.h
  misc/write_file_async.h

  caesar_usb_thread.h
  caesar_usb_thread.cpp
  command_thread.h
  command_thread.cpp
  hmd_device_camera.h
  hmd_device_camera.cpp
  hmd_driver_factory.cpp
  hmd_driver_loader.h
  hmd_driver_loader.cpp
  sense_controller.h
  sense_controller.cpp
  trigger_effect_manager.h
  trigger_effect_manager.cpp
  usb_thread_gaze.h
  usb_thread_gaze.cpp
)
target_include_directories(psvr2_openvr_driver_ex PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(psvr2_openvr_driver_ex PRIVATE shlwapi hid)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE common libcustomshare libsharemanager)

# Link our external libraries
target_link_libraries(psvr2_openvr_driver_ex PRIVATE PolyHook_2)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE openvr-headers)
target_link_libraries(psvr2_openvr_driver_ex PRIVATE libusb)

set_target_properties(psvr2_openvr_driver_ex PROPERTIES
  OUTPUT_NAME driver_playstation_vr2
)
