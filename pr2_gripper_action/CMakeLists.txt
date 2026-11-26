cmake_minimum_required(VERSION 3.8)
project(pr2_gripper_action)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(pr2_controllers_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(pr2_gripper_action src/pr2_gripper_action.cpp)
target_compile_features(pr2_gripper_action PUBLIC cxx_std_17)
target_link_libraries(pr2_gripper_action
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${pr2_controllers_msgs_TARGETS})

install(TARGETS pr2_gripper_action
  DESTINATION lib/${PROJECT_NAME})

ament_package()
