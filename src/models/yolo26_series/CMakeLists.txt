cmake_minimum_required(VERSION 3.8)
project(yolo26_series)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)

find_package(pose_common REQUIRED)
find_package(redoxi_inference REQUIRED)
find_package(redoxi_dnn_models REQUIRED)
find_package(redoxi_common_nodes REQUIRED)
find_package(redoxi_cmake_utils REQUIRED)
find_package(json_struct REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_library(yolo26_series src/yolo26_series.cpp)
add_library(yolo26_series::yolo26_series ALIAS yolo26_series)
target_compile_features(yolo26_series PUBLIC c_std_99 cxx_std_20)
target_include_directories(
  yolo26_series PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                      $<INSTALL_INTERFACE:include>)

target_precompile_headers(yolo26_series PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}/_pch.hpp)

ament_target_dependencies(yolo26_series PUBLIC pose_common redoxi_inference
                          redoxi_dnn_models redoxi_common_nodes json_struct)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS yolo26_series
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

create_composable_components(yolo26_series
  SOURCE_FILE "src/yolo26_series_node_pack.cpp"
  PLUGINS
    "redoxi_works::node_pack::detection::yolo26::BodyPoseDetector"
    "redoxi_works::node_pack::detection::yolo26::RawBodyPoseDetector"
  EXECUTABLES
    "node_pack_detection_yolo26_BodyPoseDetector"
    "node_pack_detection_yolo26_RawBodyPoseDetector")

# install python modules
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights comment the
  # line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo) comment the line
  # when this package is in a git repo and when a copyright and license is added
  # to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(pose_common redoxi_inference redoxi_dnn_models
                          redoxi_common_nodes json_struct)

ament_export_include_directories(include)
ament_export_libraries(yolo26_series)
ament_export_targets(export_${PROJECT_NAME})

ament_package()
