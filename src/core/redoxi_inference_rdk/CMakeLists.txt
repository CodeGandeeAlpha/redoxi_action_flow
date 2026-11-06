cmake_minimum_required(VERSION 3.16)
project(redoxi_inference_rdk)

find_package(ament_cmake REQUIRED)
find_package(redoxi_inference REQUIRED)
find_package(pluginlib REQUIRED)
set(RDK_ROOT "" CACHE PATH "S100 RDK SDK prefix (headers under include, libraries under lib)")
find_path(RDK_INCLUDE_DIR hobot/dnn/hb_dnn.h HINTS ${RDK_ROOT}/include)
find_library(RDK_DNN_LIBRARY dnn HINTS ${RDK_ROOT}/lib /usr/hobot/lib)
find_library(RDK_UCP_LIBRARY hbucp HINTS ${RDK_ROOT}/lib /usr/hobot/lib)
if(NOT RDK_INCLUDE_DIR OR NOT RDK_DNN_LIBRARY OR NOT RDK_UCP_LIBRARY)
  message(FATAL_ERROR "S100 RDK SDK not found: set RDK_ROOT or RDK_INCLUDE_DIR, RDK_DNN_LIBRARY, RDK_UCP_LIBRARY")
endif()

add_library(${PROJECT_NAME} SHARED src/RdkModelInference.cpp src/RdkPortData.cpp)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE ${RDK_INCLUDE_DIR})
target_compile_definitions(${PROJECT_NAME} PRIVATE REDOXI_INFERENCE_RDK_BUILDING_LIBRARY)
ament_target_dependencies(${PROJECT_NAME} PUBLIC redoxi_inference pluginlib)
target_link_libraries(${PROJECT_NAME} PRIVATE ${RDK_DNN_LIBRARY} ${RDK_UCP_LIBRARY})
# UCP registers process-exit callbacks into lazily loaded accelerator libraries.
# Keep this plugin and its SDK dependencies mapped after pluginlib releases its handle.
target_link_options(${PROJECT_NAME} PRIVATE "LINKER:-z,nodelete")
pluginlib_export_plugin_description_file(redoxi_inference plugins.xml)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(redoxi_inference pluginlib)
ament_package()
