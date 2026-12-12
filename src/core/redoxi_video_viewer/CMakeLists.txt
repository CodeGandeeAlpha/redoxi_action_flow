cmake_minimum_required(VERSION 3.8)
project(redoxi_video_viewer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rcutils REQUIRED)
find_package(redoxi_basic_cpp REQUIRED)
find_package(redoxi_common_cpp REQUIRED)
find_package(redoxi_public_msgs REQUIRED)
find_package(redoxi_common_nodes REQUIRED)
find_package(redoxi_shared_memory REQUIRED)
find_package(json_struct REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)
find_package(TBB REQUIRED)
find_package(fmt REQUIRED)
find_package(nlohmann_json REQUIRED)

set(srcfiles
  src/NativeGuiSink.cpp
  src/RosTopicSink.cpp
  src/MjpegHttpSink.cpp
  src/VideoFileSink.cpp
  src/ViewerSinkManager.cpp
  src/FrameViewerNode.cpp
  src/StandaloneViewer.cpp
)

add_library(redoxi_video_viewer ${srcfiles})
add_library(redoxi_video_viewer::redoxi_video_viewer ALIAS redoxi_video_viewer)
target_compile_features(redoxi_video_viewer PUBLIC c_std_99 cxx_std_17)
target_include_directories(redoxi_video_viewer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(redoxi_video_viewer PUBLIC
  ${OpenCV_LIBS}
  json_struct::json_struct
  Boost::boost
  Threads::Threads
  TBB::tbb
  fmt::fmt
  nlohmann_json::nlohmann_json
)

ament_target_dependencies(
  redoxi_video_viewer PUBLIC
  "rclcpp"
  "rclcpp_action"
  "rclcpp_components"
  "rclcpp_lifecycle"
  "builtin_interfaces"
  "sensor_msgs"
  "cv_bridge"
  "rcutils"
  "redoxi_basic_cpp"
  "redoxi_common_cpp"
  "redoxi_public_msgs"
  "redoxi_common_nodes"
  "redoxi_shared_memory"
)

target_compile_definitions(redoxi_video_viewer PRIVATE
  "REDOXI_VIDEO_VIEWER_BUILDING_LIBRARY"
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS redoxi_video_viewer
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

add_library(redoxi_video_viewer_components SHARED src/redoxi_video_viewer_components.cpp)
target_link_libraries(redoxi_video_viewer_components PUBLIC redoxi_video_viewer)
rclcpp_components_register_nodes(redoxi_video_viewer_components "redoxi_works::node_pack::video_viewer::FrameViewerNode")
install(TARGETS redoxi_video_viewer_components LIBRARY DESTINATION lib)

add_executable(node_pack_video_viewer_FrameViewerNode src/frame_viewer_main.cpp)
target_link_libraries(node_pack_video_viewer_FrameViewerNode PRIVATE redoxi_video_viewer)
install(TARGETS node_pack_video_viewer_FrameViewerNode RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(redoxi_video_viewer)
ament_export_targets(export_${PROJECT_NAME})

ament_export_dependencies(
  rclcpp
  rclcpp_action
  rclcpp_components
  rclcpp_lifecycle
  builtin_interfaces
  sensor_msgs
  cv_bridge
  rcutils
  redoxi_basic_cpp
  redoxi_common_cpp
  redoxi_public_msgs
  redoxi_common_nodes
  redoxi_shared_memory
  json_struct
  OpenCV
  Boost
  Threads
  TBB
  fmt
  nlohmann_json
)

ament_package()
