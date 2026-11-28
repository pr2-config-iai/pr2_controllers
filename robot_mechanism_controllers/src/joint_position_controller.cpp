/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* ROS 2 port, see joint_position_controller.h. update() is ROS 1's, with the joint read from the
 * interfaces first and the effort written to them after.
 */
#include "robot_mechanism_controllers/joint_position_controller.h"

#include <angles/angles.h>
#include <pluginlib/class_list_macros.hpp>

namespace controller
{

namespace
{
// State interface order (state_interface_configuration).
constexpr size_t POSITION = 0, VELOCITY = 1, CALIBRATED = 2;
}  // namespace

controller_interface::CallbackReturn JointPositionController::on_init()
{
  try {
    auto_declare<std::string>("joint", "");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointPositionController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  auto logger = node->get_logger();

  joint_name_ = node->get_parameter("joint").as_string();
  if (joint_name_.empty()) {
    RCLCPP_ERROR(logger, "No joint given (namespace: %s)", node->get_fully_qualified_name());
    return controller_interface::CallbackReturn::ERROR;
  }
  urdf::Model model;
  if (!model.initString(get_robot_description())) {
    RCLCPP_ERROR(logger, "Could not parse the robot description");
    return controller_interface::CallbackReturn::ERROR;
  }
  joint_ = model.getJoint(joint_name_);
  if (!joint_) {
    RCLCPP_ERROR(logger, "JointPositionController could not find joint named \"%s\"", joint_name_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (joint_->type == urdf::Joint::REVOLUTE && !joint_->limits) {
    RCLCPP_ERROR(logger, "Revolute joint \"%s\" has no limits", joint_name_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!pid_controller_.init(node, "pid")) {
    RCLCPP_ERROR(logger, "No p gain specified for pid. Namespace: %s.pid", node->get_fully_qualified_name());
    return controller_interface::CallbackReturn::ERROR;
  }

  state_pub_ = node->create_publisher<State>("~/state", 1);
  controller_state_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(state_pub_);

  sub_command_ = node->create_subscription<std_msgs::msg::Float64>(
    "~/command", rclcpp::QoS(1), [this](const std_msgs::msg::Float64::SharedPtr msg) { command_ = msg->data; });

  // ROS 1 init(robot, joint, pid): last_time_ = robot->getTime() when the controller is loaded.
  last_time_ns_ = node->now().nanoseconds();
  initialized_ = false;
  loop_count_ = 0;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration JointPositionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.push_back(joint_name_ + "/effort");
  return config;
}

controller_interface::InterfaceConfiguration JointPositionController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.push_back(joint_name_ + "/position");
  config.names.push_back(joint_name_ + "/velocity");
  config.names.push_back(joint_name_ + "/calibrated");
  return config;
}

controller_interface::CallbackReturn JointPositionController::on_activate(const rclcpp_lifecycle::State &)
{
  // A missing value (NaN) counts as not calibrated.
  if (!(state_interfaces_[CALIBRATED].get_optional().value_or(0.0) >= 0.5)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Joint %s not calibrated for JointPositionController", joint_name_.c_str());
    // FAILURE, not ERROR: the controller stays inactive and can be activated once calibrated.
    return controller_interface::CallbackReturn::FAILURE;
  }
  // ROS 1 starting()
  command_ = state_interfaces_[POSITION].get_optional().value_or(0.0);
  pid_controller_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointPositionController::on_deactivate(const rclcpp_lifecycle::State &)
{
  (void)command_interfaces_[0].set_value(0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

void JointPositionController::getGains(double & p, double & i, double & d, double & i_max, double & i_min) const
{
  p = pid_controller_.p_gain;
  i = pid_controller_.i_gain;
  d = pid_controller_.d_gain;
  i_max = pid_controller_.i_max;
  i_min = pid_controller_.i_min;
}

controller_interface::return_type JointPositionController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!(state_interfaces_[CALIBRATED].get_optional().value_or(0.0) >= 0.5)) {
    (void)command_interfaces_[0].set_value(0.0);
    return controller_interface::return_type::OK;
  }
  const double position = state_interfaces_[POSITION].get_optional().value_or(0.0);
  const double velocity = state_interfaces_[VELOCITY].get_optional().value_or(0.0);

  double error(0);
  dt_ = static_cast<double>(time.nanoseconds() - last_time_ns_) * 1e-9;

  if (!initialized_) {
    initialized_ = true;
    command_ = position;
  }
  const double command = command_;

  if (joint_->type == urdf::Joint::REVOLUTE) {
    angles::shortest_angular_distance_with_limits(position, command, joint_->limits->lower, joint_->limits->upper,
                                                  error);
  } else if (joint_->type == urdf::Joint::CONTINUOUS) {
    error = angles::shortest_angular_distance(position, command);
  } else {  // prismatic
    error = command - position;
  }

  double commanded_effort = pid_controller_.computeCommand(error, 0.0 - velocity, dt_);  // assuming desired velocity is 0
  (void)command_interfaces_[0].set_value(commanded_effort);

  if (loop_count_ % 10 == 0) {
    if (controller_state_publisher_ && controller_state_publisher_->trylock()) {
      auto & m = controller_state_publisher_->msg_;
      m.header.stamp = time;
      m.set_point = command;
      m.process_value = position;
      m.process_value_dot = velocity;
      m.error = error;
      m.time_step = dt_;
      m.command = commanded_effort;
      double dummy;
      getGains(m.p, m.i, m.d, m.i_clamp, dummy);
      controller_state_publisher_->unlockAndPublish();
    }
  }
  loop_count_++;

  last_time_ns_ = time.nanoseconds();
  return controller_interface::return_type::OK;
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::JointPositionController, controller_interface::ControllerInterface)
