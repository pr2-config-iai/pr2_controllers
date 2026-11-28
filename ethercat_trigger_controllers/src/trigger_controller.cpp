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

#include "ethercat_trigger_controllers/trigger_controller.h"

#include <cmath>

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(controller::TriggerController, controller_interface::ControllerInterface)

namespace controller
{
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

controller_interface::InterfaceConfiguration TriggerController::command_interface_configuration() const
{
  return {interface_configuration_type::INDIVIDUAL, {actuator_name_ + "/digital_out"}};
}

controller_interface::InterfaceConfiguration TriggerController::state_interface_configuration() const
{
  return {interface_configuration_type::NONE, {}};
}

CallbackReturn TriggerController::on_init()
{
  auto_declare<std::string>("actuator", "");
  auto_declare<double>("rep_rate", 1.0);
  auto_declare<double>("phase", 0.0);
  auto_declare<double>("duty_cycle", 0.5);
  auto_declare<bool>("active_low", false);
  auto_declare<bool>("running", false);
  auto_declare<bool>("pulsed", true);
  return CallbackReturn::SUCCESS;
}

CallbackReturn TriggerController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  actuator_name_ = node->get_parameter("actuator").as_string();
  if (actuator_name_.empty())
  {
    RCLCPP_ERROR(node->get_logger(), "TriggerController was not given an actuator.");
    return CallbackReturn::ERROR;
  }
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    new_config_.rep_rate = node->get_parameter("rep_rate").as_double();
    new_config_.phase = node->get_parameter("phase").as_double();
    new_config_.duty_cycle = node->get_parameter("duty_cycle").as_double();
    new_config_.active_low = node->get_parameter("active_low").as_bool();
    new_config_.running = node->get_parameter("running").as_bool();
    new_config_.pulsed = node->get_parameter("pulsed").as_bool();
  }
  rising_edge_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Header>>(
      node->create_publisher<Header>("~/rising_edge_timestamps", 10));
  falling_edge_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Header>>(
      node->create_publisher<Header>("~/falling_edge_timestamps", 10));
  set_waveform_service_ = node->create_service<SetWaveform>("~/set_waveform",
      [this](const SetWaveform::Request::SharedPtr req, SetWaveform::Response::SharedPtr)
      {
        std::lock_guard<std::mutex> lock(config_mutex_);
        new_config_ = *req;
        new_config_.active_low = !!req->active_low;
        new_config_.pulsed = !!req->pulsed;
        new_config_.running = !!req->running;
      });
  return CallbackReturn::SUCCESS;
}

CallbackReturn TriggerController::on_activate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(config_mutex_);
  config_ = new_config_;
  last_out_ = false;
  prev_tick_ = getTick(get_node()->now().seconds(), config_);
  return CallbackReturn::SUCCESS;
}

return_type TriggerController::update(const rclcpp::Time &time, const rclcpp::Duration &)
{
  // ROS 1 changed the configuration under the running update(), here it is taken over at once.
  if (std::unique_lock<std::mutex> lock(config_mutex_, std::try_to_lock); lock.owns_lock())
    config_ = new_config_;

  const double tick = getTick(time.seconds(), config_);
  bool active = false;
  if (config_.running)
  {
    if (config_.pulsed)
      active = (std::floor(prev_tick_) != std::floor(tick));
    else
      active = std::fmod(tick, 1) < config_.duty_cycle;
  }

  const bool out = active != static_cast<bool>(config_.active_low);
  std::ignore = command_interfaces_[0].set_value(out ? 1.0 : 0.0);
  if (out != last_out_)
  {
    Header msg;
    msg.stamp = time;
    (out ? rising_edge_pub_ : falling_edge_pub_)->try_publish(msg);
  }
  last_out_ = out;
  prev_tick_ = tick;
  return return_type::OK;
}

}  // namespace controller
