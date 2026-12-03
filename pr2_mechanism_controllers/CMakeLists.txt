cmake_minimum_required(VERSION 3.8)
project(pr2_mechanism_controllers)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # ROS 1 built with -O3
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
set(THIS_PACKAGE_DEPENDS
  angles controller_interface geometry_msgs hardware_interface nav_msgs pluginlib
  pr2_controllers_msgs rclcpp rclcpp_lifecycle realtime_tools robot_mechanism_controllers std_msgs tf2_msgs urdf)
foreach(dep IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# All ROS 1 messages (plain fields, no headers); SetProfile.srv belonged to the laser tilt
# controller, which is not ported.
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/BaseControllerState.msg
  msg/BaseControllerState2.msg
  msg/BaseOdometryState.msg
  msg/DebugInfo.msg
  msg/Odometer.msg
  msg/OdometryMatrix.msg
  msg/TrackLinkCmd.msg
  DEPENDENCIES geometry_msgs std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(${PROJECT_NAME}_base SHARED
  src/base_kinematics.cpp
  src/pr2_base_controller2.cpp
  src/pr2_odometry.cpp
  src/steering_direction.cpp
  src/velocity_feedforward.cpp
)
target_compile_features(${PROJECT_NAME}_base PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_base PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_base PUBLIC
  Eigen3::Eigen
  ${cpp_typesupport_target}
  angles::angles
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  robot_mechanism_controllers::robot_mechanism_controllers
  urdf::urdf
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${std_msgs_TARGETS} ${tf2_msgs_TARGETS})

add_library(${PROJECT_NAME}_gripper SHARED
  src/pr2_gripper_controller.cpp
)
target_compile_features(${PROJECT_NAME}_gripper PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_gripper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_gripper PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  robot_mechanism_controllers::robot_mechanism_controllers
  urdf::urdf
  ${pr2_controllers_msgs_TARGETS})

pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS ${PROJECT_NAME}_base ${PROJECT_NAME}_gripper EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_base_port test/test_base_port.cpp)
  target_link_libraries(test_base_port ${PROJECT_NAME}_base)
  ament_add_gtest(test_steering_direction test/test_steering_direction.cpp)
  target_link_libraries(test_steering_direction ${PROJECT_NAME}_base)
  ament_add_gtest(test_velocity_feedforward test/test_velocity_feedforward.cpp)
  target_link_libraries(test_velocity_feedforward ${PROJECT_NAME}_base)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rosidl_default_runtime eigen3_cmake_module Eigen3 ${THIS_PACKAGE_DEPENDS})
ament_package()
