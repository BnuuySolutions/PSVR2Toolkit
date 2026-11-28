add_library(libsharemanager STATIC
  share_manager.cpp
)
target_include_directories(libsharemanager PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# Require libcrossipc
target_link_libraries(libsharemanager PUBLIC common libcrossipc)
# And its headers
target_include_directories(libsharemanager PUBLIC ${CMAKE_SOURCE_DIR}/projects/libcrossipc)
