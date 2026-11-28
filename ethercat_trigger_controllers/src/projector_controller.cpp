/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2009, Willow Garage, Inc.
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

#include "ethercat_trigger_controllers/projector_controller.h"

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(controller::ProjectorController, controller_interface::ControllerInterface)

namespace controller
{
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

namespace
{
enum Command { ENABLE, CURRENT, PULSE_REPLICATOR };
enum State { RISING, FALLING };
}  // namespace

controller_interface::InterfaceConfiguration ProjectorController::command_interface_configuration() const
{
  return {interface_configuration_type::INDIVIDUAL,
          {actuator_name_ + "/enable", actuator_name_ + "/current", actuator_name_ + "/pulse_replicator"}};
}

controller_interface::InterfaceConfiguration ProjectorController::state_interface_configuration() const
{
  return {interface_configuration_type::INDIVIDUAL,
          {actuator_name_ + "/rising_timestamp_us", actuator_name_ + "/falling_timestamp_us"}};
}

CallbackReturn ProjectorController::on_init()
{
  auto_declare<std::string>("actuator", "");
  auto_declare<double>("current", 27.0);
  return CallbackReturn::SUCCESS;
}

CallbackReturn ProjectorController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  actuator_name_ = node->get_parameter("actuator").as_string();
  if (actuator_name_.empty())
  {
    RCLCPP_ERROR(node->get_logger(), "ProjectorController was not given an actuator.");
    return CallbackReturn::ERROR;
  }
  current_setting_ = node->get_parameter("current").as_double();
  rising_edge_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Header>>(
      node->create_publisher<Header>("~/rising_edge_timestamps", 10));
  falling_edge_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Header>>(
      node->create_publisher<Header>("~/falling_edge_timestamps", 10));
  return CallbackReturn::SUCCESS;
}

CallbackReturn ProjectorController::on_activate(const rclcpp_lifecycle::State &)
{
  old_rising_ = state_interfaces_[RISING].get_optional().value_or(0.0);
  old_falling_ = state_interfaces_[FALLING].get_optional().value_or(0.0);
  std::ignore = command_interfaces_[CURRENT].set_value(0.0);  // until the first update(), as in ROS 1
  std::ignore = command_interfaces_[PULSE_REPLICATOR].set_value(0.0);
  std::ignore = command_interfaces_[ENABLE].set_value(1.0);
  return CallbackReturn::SUCCESS;
}

CallbackReturn ProjectorController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // The hardware component also does this itself when the interfaces are released.
  std::ignore = command_interfaces_[ENABLE].set_value(0.0);
  std::ignore = command_interfaces_[PULSE_REPLICATOR].set_value(1.0);
  std::ignore = command_interfaces_[CURRENT].set_value(0.0);
  return CallbackReturn::SUCCESS;
}

return_type ProjectorController::update(const rclcpp::Time &time, const rclcpp::Duration &)
{
  std::ignore = command_interfaces_[CURRENT].set_value(current_setting_);

  // As ROS 1: the time of this cycle, rounded down to 1 ms, not that of the edge
  Header msg;
  msg.stamp = rclcpp::Time(time.nanoseconds() - time.nanoseconds() % 1000000, time.get_clock_type());
  const double falling = state_interfaces_[FALLING].get_optional().value_or(old_falling_);
  const double rising = state_interfaces_[RISING].get_optional().value_or(old_rising_);
  if (falling != old_falling_)
  {
    old_falling_ = falling;
    falling_edge_pub_->try_publish(msg);
  }
  if (rising != old_rising_)
  {
    old_rising_ = rising;
    rising_edge_pub_->try_publish(msg);
  }
  return return_type::OK;
}

}  // namespace controller
