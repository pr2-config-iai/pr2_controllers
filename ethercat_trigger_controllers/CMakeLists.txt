cmake_minimum_required(VERSION 3.8)
project(ethercat_trigger_controllers)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # ROS 1 built with -O3
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
set(THIS_PACKAGE_DEPENDS
  controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools std_msgs)
foreach(dep IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/MultiWaveform.msg
  msg/MultiWaveformTransition.msg
  srv/SetMultiWaveform.srv
  srv/SetWaveform.srv)
rosidl_get_typesupport_target(typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

# The interfaces have the package's name as their target, so the library needs another one.
add_library(${PROJECT_NAME}_plugins SHARED
  src/multi_trigger_controller.cpp
  src/projector_controller.cpp
  src/trigger_controller.cpp)
set_target_properties(${PROJECT_NAME}_plugins PROPERTIES OUTPUT_NAME ${PROJECT_NAME})
target_compile_features(${PROJECT_NAME}_plugins PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_plugins PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  ${std_msgs_TARGETS}
  "${typesupport_target}")
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS ${PROJECT_NAME}_plugins
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/${PROJECT_NAME} DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  ament_add_gtest(test_trigger_controllers test/test_trigger_controllers.cpp
    ENV ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_trigger_controllers ${PROJECT_NAME}_plugins ${lifecycle_msgs_TARGETS})
endif()

ament_export_dependencies(rosidl_default_runtime ${THIS_PACKAGE_DEPENDS})
ament_package()
