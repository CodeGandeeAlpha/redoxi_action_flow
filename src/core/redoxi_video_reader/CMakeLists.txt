cmake_minimum_required(VERSION 3.8)
project(redoxi_video_reader)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(redoxi_common_cpp REQUIRED)
find_package(redoxi_public_msgs REQUIRED)
find_package(redoxi_common_nodes REQUIRED)
find_package(redoxi_shared_memory REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcutils REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(fmt REQUIRED)
find_package(TBB REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(redoxi_cmake_utils REQUIRED)

# Find Boost (header-only)
find_package(Boost REQUIRED)

# Optional libav (libavformat / libavcodec / libavutil) for hardware-fed demux and SW fallback decode
find_package(PkgConfig QUIET)
set(RDX_HAVE_LIBAV 0)
if(PkgConfig_FOUND)
  pkg_check_modules(LIBAV QUIET libavformat libavcodec libavutil)
  if(LIBAV_FOUND)
    set(RDX_HAVE_LIBAV 1)
    message(STATUS "redoxi_video_reader: found libav (libavformat/libavcodec/libavutil)")
  else()
    message(STATUS "redoxi_video_reader: libav not found; building with portable OpenCV fallback (RDX_HAVE_LIBAV=0)")
  endif()
endif()

# Optional libyuv for NEON/SIMD NV12/YUYV color conversion and scaling
include(CheckCXXSourceCompiles)
set(RDX_HAVE_LIBYUV 0)
set(RDX_HAVE_LIBYUV_NV12_SCALE 0)
set(RDX_HAVE_LIBYUV_YUY2_TO_NV12 0)
find_path(LIBYUV_INCLUDE_DIR NAMES libyuv.h libyuv/convert_from.h)
find_library(LIBYUV_LIBRARY NAMES yuv)
if(LIBYUV_INCLUDE_DIR AND LIBYUV_LIBRARY)
  set(RDX_HAVE_LIBYUV 1)
  message(STATUS "redoxi_video_reader: found libyuv (${LIBYUV_LIBRARY})")
  set(CMAKE_REQUIRED_INCLUDES "${LIBYUV_INCLUDE_DIR}")
  set(CMAKE_REQUIRED_LIBRARIES "${LIBYUV_LIBRARY}")
  check_cxx_source_compiles("
    #include <libyuv/scale.h>
    int main() {
      return libyuv::NV12Scale(nullptr, 0, nullptr, 0, 0, 0, nullptr, 0, nullptr, 0, 0, 0, libyuv::kFilterBilinear);
    }" RDX_CHECK_LIBYUV_NV12_SCALE)
  if(RDX_CHECK_LIBYUV_NV12_SCALE)
    set(RDX_HAVE_LIBYUV_NV12_SCALE 1)
  endif()
  check_cxx_source_compiles("
    #include <libyuv/convert.h>
    int main() {
      return libyuv::YUY2ToNV12(nullptr, 0, nullptr, 0, nullptr, 0, 0, 0);
    }" RDX_CHECK_LIBYUV_YUY2_TO_NV12)
  if(RDX_CHECK_LIBYUV_YUY2_TO_NV12)
    set(RDX_HAVE_LIBYUV_YUY2_TO_NV12 1)
  endif()
  unset(CMAKE_REQUIRED_INCLUDES)
  unset(CMAKE_REQUIRED_LIBRARIES)
else()
  message(STATUS "redoxi_video_reader: libyuv not found; building with OpenCV fallback (RDX_HAVE_LIBYUV=0)")
endif()


set(srcfiles
  src/redoxi_video_reader.cpp
  src/VideoSourceFromUrl.cpp
  src/base/VideoReaderBase.cpp
  src/base/VideoReaderBaseTypes.cpp
  src/base/VideoReaderBackendOptions.cpp
  src/FFmpegVideoReader.cpp
  src/backends/Nv12ColorConvert.cpp
  src/backends/CpuVideoBackends.cpp
  src/backends/VideoBackendLoader.cpp
  src/backends/VideoIngestPipeline.cpp
  src/FileVideoReader.cpp
  src/IpCameraVideoReader.cpp
  src/UsbCameraVideoReader.cpp
)

add_library(redoxi_video_reader ${srcfiles})
add_library(redoxi_video_reader::redoxi_video_reader ALIAS redoxi_video_reader)
target_compile_features(redoxi_video_reader PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(redoxi_video_reader PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(redoxi_video_reader PUBLIC 
  TBB::tbb 
  Boost::boost 
  fmt::fmt
  nlohmann_json::nlohmann_json
)  # Link TBB to your target

ament_target_dependencies(
  redoxi_video_reader PUBLIC
  "rclcpp"
  "rclcpp_action"
  "redoxi_common_cpp"
  "redoxi_public_msgs"
  "sensor_msgs"
  "rcutils"
  "cv_bridge"
  "redoxi_common_nodes"
  "redoxi_shared_memory"
  "rclcpp_components"
  "pluginlib"
)

target_compile_definitions(redoxi_video_reader PUBLIC
  "RDX_HAVE_LIBAV=${RDX_HAVE_LIBAV}"
  "RDX_HAVE_LIBYUV=${RDX_HAVE_LIBYUV}"
)
target_compile_definitions(redoxi_video_reader PRIVATE
  "REDOXI_VIDEO_READER_BUILDING_LIBRARY"
  "RDX_HAVE_LIBYUV_NV12_SCALE=${RDX_HAVE_LIBYUV_NV12_SCALE}"
  "RDX_HAVE_LIBYUV_YUY2_TO_NV12=${RDX_HAVE_LIBYUV_YUY2_TO_NV12}"
)

if(RDX_HAVE_LIBAV)
  target_include_directories(redoxi_video_reader PRIVATE ${LIBAV_INCLUDE_DIRS})
  target_link_libraries(redoxi_video_reader PRIVATE ${LIBAV_LINK_LIBRARIES})
endif()

if(RDX_HAVE_LIBYUV)
  target_include_directories(redoxi_video_reader PRIVATE ${LIBYUV_INCLUDE_DIR})
  target_link_libraries(redoxi_video_reader PRIVATE ${LIBYUV_LIBRARY})
endif()

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS redoxi_video_reader
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# create composable components
# macro(create_composable_components ProjectName)
#   cmake_parse_arguments(ARG "" "SOURCE_FILE" "PLUGINS;EXECUTABLES" ${ARGN})
  
#   # Set default source file if not provided
#   if(NOT ARG_SOURCE_FILE)
#     set(ARG_SOURCE_FILE "src/${ProjectName}_components.cpp")
#   endif()

#   # Create components library
#   add_library(${ProjectName}_components ${ARG_SOURCE_FILE})
#   target_link_libraries(${ProjectName}_components PUBLIC ${ProjectName})

#   # Register each plugin
#   list(LENGTH ARG_PLUGINS num_plugins)
#   math(EXPR last_idx "${num_plugins} - 1")
  
#   foreach(idx RANGE ${last_idx})
#     list(GET ARG_PLUGINS ${idx} plugin)
    
#     # Use provided executable name if available, otherwise generate one
#     if(DEFINED ARG_EXECUTABLES)
#       list(GET ARG_EXECUTABLES ${idx} exec_name)
#     else()
#       string(REPLACE "::" "_" exec_name "${plugin}")
#       set(exec_name "node_executable_${exec_name}")
#     endif()
    
#     rclcpp_components_register_node(${ProjectName}_components
#       PLUGIN "${plugin}"
#       EXECUTABLE ${exec_name}
#     )
#   endforeach()

#   # Install targets
#   install(TARGETS ${ProjectName}_components
#     ARCHIVE DESTINATION lib
#     LIBRARY DESTINATION lib
#     RUNTIME DESTINATION bin)
# endmacro()

# Call the function with project-specific parameters
create_composable_components(redoxi_video_reader
  SOURCE_FILE "src/redoxi_video_reader_components.cpp"
  PLUGINS
    "redoxi_works::node_pack::video_readers::VideoSourceFromUrl"
    "redoxi_works::node_pack::video_readers::FFmpegVideoReader"
    "redoxi_works::node_pack::video_readers::FileVideoReader"
    "redoxi_works::node_pack::video_readers::IpCameraVideoReader"
    "redoxi_works::node_pack::video_readers::UsbCameraVideoReader"
  EXECUTABLES
    "node_pack_video_readers_VideoSourceFromUrl"
    "node_pack_video_readers_FFmpegVideoReader"
    "node_pack_video_readers_FileVideoReader"
    "node_pack_video_readers_IpCameraVideoReader"
    "node_pack_video_readers_UsbCameraVideoReader"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(
  include
)
ament_export_libraries(
  redoxi_video_reader
)
ament_export_targets(
  export_${PROJECT_NAME}
)

# use these so that downstream packages can find the dependencies without explicitly listing them
ament_export_dependencies(
  rclcpp
  rclcpp_action
  redoxi_common_cpp
  redoxi_public_msgs
  sensor_msgs
  rcutils
  cv_bridge
  nlohmann_json
  Boost
  redoxi_common_nodes
  redoxi_shared_memory
  rclcpp_components
  pluginlib
)


ament_package()
