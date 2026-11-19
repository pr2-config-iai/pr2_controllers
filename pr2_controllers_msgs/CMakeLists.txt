cmake_minimum_required(VERSION 3.8)
project(pr2_controllers_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(action_msgs REQUIRED)

file(GLOB _msgs RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} msg/*.msg)
file(GLOB _srvs RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} srv/*.srv)
file(GLOB _actions RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} action/*.action)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${_msgs} ${_srvs} ${_actions}
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs trajectory_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
