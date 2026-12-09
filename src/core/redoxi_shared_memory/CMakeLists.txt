cmake_minimum_required(VERSION 3.8)
project(redoxi_shared_memory)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rcutils REQUIRED)
find_package(json_struct REQUIRED)
find_package(redoxi_basic_cpp REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# Pure C11 zero-dependency POSIX shared-memory ABI library (rt + pthread only)
add_library(redoxi_shm_c SHARED src/redoxi_shm_c.c)
add_library(redoxi_shared_memory::redoxi_shm_c ALIAS redoxi_shm_c)
target_compile_features(redoxi_shm_c PRIVATE c_std_11)
target_include_directories(redoxi_shm_c PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(redoxi_shm_c PRIVATE "REDOXI_SHM_C_BUILDING_LIBRARY")
target_link_libraries(redoxi_shm_c PRIVATE rt pthread)

add_library(redoxi_shared_memory
  src/redoxi_shared_memory.cpp
  src/SharedMemoryFactory.cpp
  src/ExpirationCache.cpp
  src/PosixShmManager.cpp
  src/PosixShmClient.cpp)
add_library(redoxi_shared_memory::redoxi_shared_memory ALIAS redoxi_shared_memory)
target_compile_features(redoxi_shared_memory PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(redoxi_shared_memory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_include_directories(redoxi_shared_memory PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(redoxi_shared_memory PUBLIC redoxi_shm_c ${OpenCV_LIBS} json_struct::json_struct)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(redoxi_shared_memory PRIVATE "REDOXI_SHARED_MEMORY_BUILDING_LIBRARY")

ament_target_dependencies(redoxi_shared_memory PUBLIC pluginlib rclcpp rcutils redoxi_basic_cpp)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  TARGETS redoxi_shm_c redoxi_shared_memory
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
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
  redoxi_shared_memory
  redoxi_shm_c
)
ament_export_targets(
  export_${PROJECT_NAME}
)

ament_export_dependencies(
  rclcpp
  pluginlib
  OpenCV
  json_struct
  redoxi_basic_cpp
)


ament_package()
