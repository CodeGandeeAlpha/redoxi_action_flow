cmake_minimum_required(VERSION 3.16)
project(redoxi_video_reader_rdk)

find_package(ament_cmake REQUIRED)
find_package(redoxi_video_reader REQUIRED)
find_package(pluginlib REQUIRED)

set(RDK_ROOT "" CACHE PATH "S100P RDK SDK prefix (headers under include, libraries under lib)")
set(_rdk_include_paths /usr/hobot/include)
set(_rdk_lib_paths /usr/hobot/lib)
if(RDK_ROOT)
  list(PREPEND _rdk_include_paths "${RDK_ROOT}/include")
  list(PREPEND _rdk_lib_paths "${RDK_ROOT}/lib")
endif()

# Guard against stale caches that picked Ubuntu's unrelated /lib/libvpf.so (GIS VPF library).
if(DEFINED RDK_VPF_LIBRARY AND RDK_VPF_LIBRARY MATCHES "^(/usr)?/lib(/|$)")
  unset(RDK_VPF_LIBRARY CACHE)
endif()

find_path(RDK_MEDIA_INCLUDE_DIR hb_media_codec.h PATHS ${_rdk_include_paths} NO_DEFAULT_PATH)
find_path(RDK_VPF_INCLUDE_DIR hbn_vpf_interface.h PATHS ${_rdk_include_paths} NO_DEFAULT_PATH)
find_path(RDK_MEM_INCLUDE_DIR hb_mem_mgr.h PATHS ${_rdk_include_paths} NO_DEFAULT_PATH)

find_library(RDK_MULTIMEDIA_LIBRARY multimedia PATHS ${_rdk_lib_paths} NO_DEFAULT_PATH)
find_library(RDK_VPF_LIBRARY vpf PATHS ${_rdk_lib_paths} NO_DEFAULT_PATH)
find_library(RDK_HBMEM_LIBRARY hbmem PATHS ${_rdk_lib_paths} NO_DEFAULT_PATH)

if(NOT RDK_MEDIA_INCLUDE_DIR OR NOT RDK_VPF_INCLUDE_DIR OR NOT RDK_MEM_INCLUDE_DIR
   OR NOT RDK_MULTIMEDIA_LIBRARY OR NOT RDK_VPF_LIBRARY OR NOT RDK_HBMEM_LIBRARY)
  message(FATAL_ERROR
    "S100P RDK multimedia SDK not found: set RDK_ROOT or "
    "RDK_MEDIA_INCLUDE_DIR, RDK_VPF_INCLUDE_DIR, RDK_MEM_INCLUDE_DIR, "
    "RDK_MULTIMEDIA_LIBRARY, RDK_VPF_LIBRARY, RDK_HBMEM_LIBRARY")
endif()

add_library(${PROJECT_NAME} SHARED
  src/HbMemModuleGuard.cpp
  src/RdkMediaCodecDecoder.cpp
  src/RdkPymFrameScaler.cpp
  src/plugin_registration.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
  ${RDK_MEDIA_INCLUDE_DIR}
  ${RDK_VPF_INCLUDE_DIR}
  ${RDK_MEM_INCLUDE_DIR}
)
target_compile_definitions(${PROJECT_NAME} PRIVATE REDOXI_VIDEO_READER_RDK_BUILDING_LIBRARY)

ament_target_dependencies(${PROJECT_NAME} PUBLIC redoxi_video_reader pluginlib)
target_link_libraries(${PROJECT_NAME} PRIVATE
  ${RDK_MULTIMEDIA_LIBRARY}
  ${RDK_VPF_LIBRARY}
  ${RDK_HBMEM_LIBRARY}
)

# Hobot multimedia/VPF/hbmem runtime libraries retain process-global state and exit hooks.
# Keep this plugin and its SDK dependencies mapped after pluginlib releases its handle,
# and fail at link time if any Hobot SDK symbol is unresolved.
target_link_options(${PROJECT_NAME} PRIVATE "LINKER:-z,nodelete" "LINKER:--no-undefined")

pluginlib_export_plugin_description_file(redoxi_video_reader plugins.xml)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(redoxi_video_reader pluginlib)
ament_package()
