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

/* ROS 2 port, see pr2_gripper_controller.h. update() is ROS 1's, with the joint read from the
 * interfaces first and the effort written to them after.
 */
#include "pr2_mechanism_controllers/pr2_gripper_controller.h"

#include <algorithm>

#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace controller
{

namespace
{
// State interface order (state_interface_configuration).
constexpr size_t POSITION = 0, VELOCITY = 1, CALIBRATED = 2;
}  // namespace

controller_interface::CallbackReturn Pr2GripperController::on_init()
{
  try {
    auto_declare<std::string>("joint", "");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Pr2GripperController::on_configure(const rclcpp_lifecycle::State &)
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
  auto joint = model.getJoint(joint_name_);
  if (!joint) {
    RCLCPP_ERROR(logger, "Could not find joint named \"%s\" (namespace: %s)", joint_name_.c_str(),
                 node->get_fully_qualified_name());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (joint->type != urdf::Joint::PRISMATIC) {
    RCLCPP_ERROR(logger, "The joint \"%s\" was not prismatic (namespace: %s)", joint_name_.c_str(),
                 node->get_fully_qualified_name());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!pid_.init(node, "pid")) {
    RCLCPP_ERROR(logger, "Could not initialize the pid (no pid.p)");
    return controller_interface::CallbackReturn::ERROR;
  }

  state_pub_ = node->create_publisher<State>("~/state", 1);
  controller_state_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(state_pub_);

  sub_command_ = node->create_subscription<Command>(
    "~/command", rclcpp::QoS(1),
    [this](const Command::SharedPtr msg) { command_buffer_.writeFromNonRT(*msg); });

  RCLCPP_INFO(logger, "Joint %s, p %g, i %g, d %g", joint_name_.c_str(), pid_.p_gain, pid_.i_gain, pid_.d_gain);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration Pr2GripperController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.push_back(joint_name_ + "/effort");
  return config;
}

controller_interface::InterfaceConfiguration Pr2GripperController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.push_back(joint_name_ + "/position");
  config.names.push_back(joint_name_ + "/velocity");
  // ROS 1 refused to load and skipped updates with an uncalibrated joint; the hardware exports the flag.
  config.names.push_back(joint_name_ + "/calibrated");
  return config;
}

controller_interface::CallbackReturn Pr2GripperController::on_activate(const rclcpp_lifecycle::State &)
{
  // A missing value (NaN) counts as not calibrated.
  if (!(state_interfaces_[CALIBRATED].get_optional().value_or(0.0) >= 0.5)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Joint %s is not calibrated (namespace: %s)", joint_name_.c_str(),
                 get_node()->get_fully_qualified_name());
    // FAILURE, not ERROR: the controller stays inactive and can be activated once calibrated.
    return controller_interface::CallbackReturn::FAILURE;
  }
  // ROS 1 starting(): hold the current position with zero effort until a command arrives.
  Command c;
  c.position = state_interfaces_[POSITION].get_optional().value_or(0.0);
  c.max_effort = 0.0;
  command_buffer_.writeFromNonRT(c);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Pr2GripperController::on_deactivate(const rclcpp_lifecycle::State &)
{
  (void)command_interfaces_[0].set_value(0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type Pr2GripperController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!(state_interfaces_[CALIBRATED].get_optional().value_or(0.0) >= 0.5)) {
    (void)command_interfaces_[0].set_value(0.0);
    return controller_interface::return_type::OK;
  }
  const double position = state_interfaces_[POSITION].get_optional().value_or(0.0);
  const double velocity = state_interfaces_[VELOCITY].get_optional().value_or(0.0);

  double error(0);
  // As ROS 1: the time since the previous update, from 0 for the first one (only the integral uses it).
  const double dt = (time - rclcpp::Time(last_time_.nanoseconds(), time.get_clock_type())).seconds();

  const Command * command = command_buffer_.readFromRT();

  // Computes the position error
  error = command->position - position;

  // Sets the effort (limited)
  double effort = pid_.computeCommand(error, 0.0 - velocity, dt);
  if (command->max_effort >= 0.0) {
    effort = std::max(-command->max_effort, std::min(effort, command->max_effort));
  }
  (void)command_interfaces_[0].set_value(effort);

  if (loop_count_ % 10 == 0) {
    if (controller_state_publisher_ && controller_state_publisher_->trylock()) {
      auto & m = controller_state_publisher_->msg_;
      m.header.stamp = time;
      m.set_point = command->position;
      m.process_value = position;
      m.process_value_dot = velocity;
      m.error = error;
      m.time_step = dt;
      m.command = effort;
      // ROS 1 getGains(p, i, d, i_max, i_min): i_clamp is i_max.
      m.p = pid_.p_gain;
      m.i = pid_.i_gain;
      m.d = pid_.d_gain;
      m.i_clamp = pid_.i_max;
      controller_state_publisher_->unlockAndPublish();
    }
  }
  loop_count_++;

  last_time_ = time;
  return controller_interface::return_type::OK;
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::Pr2GripperController, controller_interface::ControllerInterface)
