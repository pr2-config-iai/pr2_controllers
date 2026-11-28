cmake_minimum_required(VERSION 3.8)
project(pr2_calibration_controllers)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # ROS 1 built with -O3
endif()

find_package(ament_cmake REQUIRED)
set(THIS_PACKAGE_DEPENDS
  controller_interface hardware_interface pluginlib pr2_controllers_msgs rclcpp rclcpp_lifecycle
  realtime_tools robot_mechanism_controllers std_msgs urdf)
foreach(dep IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

# FakeCalibrationController (src/fake_calibration_controller.cpp) is not built: nothing uses it.
add_library(${PROJECT_NAME} SHARED
  src/caster_calibration_controller.cpp
  src/gripper_calibration_controller.cpp
  src/joint_calibration_controller.cpp
  src/wrist_calibration_controller.cpp
  src/ros2_port.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  robot_mechanism_controllers::robot_mechanism_controllers
  urdf::urdf
  ${pr2_controllers_msgs_TARGETS} ${std_msgs_TARGETS})
target_link_libraries(${PROJECT_NAME} PRIVATE tinyxml2::tinyxml2)

pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES
  include/pr2_calibration_controllers/caster_calibration_controller.h
  include/pr2_calibration_controllers/gripper_calibration_controller.h
  include/pr2_calibration_controllers/joint_calibration_controller.h
  include/pr2_calibration_controllers/ros2_port.h
  include/pr2_calibration_controllers/wrist_calibration_controller.h
  DESTINATION include/${PROJECT_NAME}/pr2_calibration_controllers)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(pr2_mechanism_model REQUIRED)
  find_package(pr2_hardware_interface REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(TINYXML REQUIRED IMPORTED_TARGET tinyxml)  # pr2_mechanism_model's (TinyXML 1)
  # The controllers against simulated joints, and WristTransmissionMath against WristTransmission.
  ament_add_gtest(test_wrist_calibration test/test_wrist_calibration.cpp TIMEOUT 120)
  target_link_libraries(test_wrist_calibration ${PROJECT_NAME}
    pr2_mechanism_model::pr2_mechanism_model pr2_mechanism_model::pr2_mechanism_model_transmissions pr2_hardware_interface::pr2_hardware_interface
    PkgConfig::TINYXML)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_DEPENDS})
ament_package()
