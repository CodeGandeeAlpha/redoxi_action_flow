cmake_minimum_required(VERSION 3.8)
project(yolo_common)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(redoxi_common_nodes REQUIRED)
find_package(redoxi_dnn_models REQUIRED)
find_package(json_struct REQUIRED)

install(DIRECTORY include/ DESTINATION include)
ament_python_install_package(${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_dependencies(redoxi_common_nodes redoxi_dnn_models json_struct)
ament_package()
