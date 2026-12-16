cmake_minimum_required(VERSION 3.8)
project(rtmo_series)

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

add_library(rtmo_series src/rtmo_series.cpp)
add_library(rtmo_series::rtmo_series ALIAS rtmo_series)
target_compile_features(rtmo_series PUBLIC c_std_99 cxx_std_20)
target_include_directories(
  rtmo_series PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                      $<INSTALL_INTERFACE:include>)

target_precompile_headers(rtmo_series PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}/_pch.hpp)

ament_target_dependencies(rtmo_series PUBLIC pose_common redoxi_inference
                          redoxi_dnn_models redoxi_common_nodes json_struct)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS rtmo_series
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

create_composable_components(rtmo_series
  SOURCE_FILE "src/rtmo_series_node_pack.cpp"
  PLUGINS
    "redoxi_works::node_pack::detection::rtmo::BodyPoseDetector"
    "redoxi_works::node_pack::detection::rtmo::RawBodyPoseDetector"
  EXECUTABLES
    "node_pack_detection_rtmo_BodyPoseDetector"
    "node_pack_detection_rtmo_RawBodyPoseDetector")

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
ament_export_libraries(rtmo_series)
ament_export_targets(export_${PROJECT_NAME})

ament_package()
