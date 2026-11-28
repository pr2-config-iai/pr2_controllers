cmake_minimum_required(VERSION 3.8)
project(robot_mechanism_controllers)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # ROS 1 built with -O3
endif()

find_package(ament_cmake REQUIRED)
set(THIS_PACKAGE_DEPENDS
  angles controller_interface hardware_interface pluginlib pr2_controllers_msgs rclcpp
  rclcpp_lifecycle realtime_tools std_msgs urdf)
foreach(dep IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# Ported: JointPositionController (plugin), JointVelocityController (embedded by the calibration
# controllers), Ros1Pid (header only). The other ROS 1 sources here are not built.
add_library(${PROJECT_NAME} SHARED
  src/joint_position_controller.cpp
  src/joint_velocity_controller.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  angles::angles
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  urdf::urdf
  ${pr2_controllers_msgs_TARGETS} ${std_msgs_TARGETS})

pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES
  include/robot_mechanism_controllers/joint_position_controller.h
  include/robot_mechanism_controllers/joint_velocity_controller.h
  include/robot_mechanism_controllers/ros1_pid.h
  DESTINATION include/${PROJECT_NAME}/robot_mechanism_controllers)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ros1_pid test/test_ros1_pid.cpp)
  target_link_libraries(test_ros1_pid ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_DEPENDS})
ament_package()
