cmake_minimum_required(VERSION 3.8)
project(see2pick_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickCube.action"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
