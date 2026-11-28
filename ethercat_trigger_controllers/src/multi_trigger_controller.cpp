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

#include "ethercat_trigger_controllers/multi_trigger_controller.h"

#include <cmath>
#include <limits>

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(controller::MultiTriggerController, controller_interface::ControllerInterface)

namespace controller
{
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

std::string checkWaveform(const ethercat_trigger_controllers::msg::MultiWaveform &waveform)
{
  // ROS 1 checked the number of the current period instead of the period.
  if (!std::isfinite(waveform.period) || waveform.period <= 0)
    return "MultiTrigger period must be >0.";
  if (!std::isfinite(waveform.zero_offset))
    return "MultiTrigger zero_offset must be finite.";
  if (waveform.transitions.empty())  // ROS 1 read past the end of the list
    return "MultiTrigger needs at least one transition.";
  double prev_time = -1;  // There is a check for negative values below.
  for (const auto &trans : waveform.transitions)
  {
    if (!(trans.time >= 0 && trans.time < waveform.period))
      return "MultiTrigger transition time (" + std::to_string(trans.time) + ") must be >= 0 and < period (" +
             std::to_string(waveform.period) + ").";
    if (prev_time >= trans.time)
      return "MultiTrigger transition times must be in increasing order. " + std::to_string(prev_time) +
             " >= " + std::to_string(trans.time);
    if (trans.value > std::numeric_limits<uint8_t>::max())  // the output has 8 bits, ROS 1 cut the rest off
      return "MultiTrigger values must be <= 255, got " + std::to_string(trans.value) + ".";
    prev_time = trans.time;
  }
  return "";
}

WaveformPosition nextTransition(const ethercat_trigger_controllers::msg::MultiWaveform &waveform, double now)
{
  // ROS 1 rounded to the nearest period. Past the last transition it went on to the next period,
  // but with the time of the old one: that transition came at once, as an extra edge.
  WaveformPosition next;
  next.period = std::floor((now - waveform.zero_offset) / waveform.period);
  const auto time = [&]() { return waveform.transitions[next.index].time + waveform.period * next.period + waveform.zero_offset; };
  while (time() < now)
  {
    if (++next.index == waveform.transitions.size())
    {
      next.index = 0;
      next.period++;
    }
  }
  next.time = time();
  return next;
}

controller_interface::InterfaceConfiguration MultiTriggerController::command_interface_configuration() const
{
  return {interface_configuration_type::INDIVIDUAL, {digital_output_name_ + "/digital_out"}};
}

controller_interface::InterfaceConfiguration MultiTriggerController::state_interface_configuration() const
{
  return {interface_configuration_type::NONE, {}};
}

CallbackReturn MultiTriggerController::on_init()
{
  auto_declare<std::string>("digital_output", "");
  auto_declare<double>("period", 1.0);
  auto_declare<double>("zero_offset", 0.0);
  auto_declare<std::vector<double>>("times", std::vector<double>());
  auto_declare<std::vector<int64_t>>("values", std::vector<int64_t>());
  auto_declare<std::vector<std::string>>("topics", std::vector<std::string>());
  return CallbackReturn::SUCCESS;
}

CallbackReturn MultiTriggerController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  digital_output_name_ = node->get_parameter("digital_output").as_string();
  if (digital_output_name_.empty())
  {
    RCLCPP_ERROR(node->get_logger(), "MultiTriggerController was not given a digital_output parameter.");
    return CallbackReturn::ERROR;
  }
  waveform_pub_ = node->create_publisher<MultiWaveform>("~/waveform", rclcpp::QoS(1).transient_local());

  const auto times = node->get_parameter("times").as_double_array();
  const auto values = node->get_parameter("values").as_integer_array();
  const auto topics = node->get_parameter("topics").as_string_array();
  if (times.size() != values.size() || times.size() != topics.size())
  {
    RCLCPP_ERROR(node->get_logger(), "'topics', 'times' and 'values' must have the same length.");
    return CallbackReturn::ERROR;
  }
  if (!times.empty())
  {
    SetMultiWaveform::Request req;
    req.waveform.period = node->get_parameter("period").as_double();
    req.waveform.zero_offset = node->get_parameter("zero_offset").as_double();
    for (size_t i = 0; i < times.size(); i++)
    {
      if (values[i] < 0 || values[i] > std::numeric_limits<uint8_t>::max())
      {
        RCLCPP_ERROR(node->get_logger(), "'values' must be within 0 and 255.");
        return CallbackReturn::ERROR;
      }
      ethercat_trigger_controllers::msg::MultiWaveformTransition t;
      t.time = times[i];
      t.value = static_cast<uint32_t>(values[i]);
      t.topic = topics[i];
      req.waveform.transitions.push_back(t);
    }
    SetMultiWaveform::Response resp;
    setMultiWaveform(req, resp);
    if (!resp.success)
      return CallbackReturn::ERROR;
  }
  set_waveform_service_ = node->create_service<SetMultiWaveform>("~/set_waveform",
      [this](const SetMultiWaveform::Request::SharedPtr req, SetMultiWaveform::Response::SharedPtr resp)
      { setMultiWaveform(*req, *resp); });
  return CallbackReturn::SUCCESS;
}

CallbackReturn MultiTriggerController::on_activate(const rclcpp_lifecycle::State &)
{
  // Keep the waveform (also over the restart before a motor release, D26), from now on.
  std::lock_guard<std::mutex> lock(config_mutex_);
  if (!config_.transitions.empty())
    next_ = nextTransition(config_, get_node()->now().seconds());
  return CallbackReturn::SUCCESS;
}

return_type MultiTriggerController::update(const rclcpp::Time &time, const rclcpp::Duration &)
{
  std::unique_lock<std::mutex> lock(config_mutex_, std::try_to_lock);
  if (!lock.owns_lock() || config_.transitions.empty())
    return return_type::OK;  // If we missed the lock, then hold current value for now.

  const double now = time.seconds();
  // Usually only happens at most once per update. At most 10 times, as in ROS 1, for the realtime loop.
  for (int i = 0; i < 10 && now >= next_.time; i++)
  {
    std::ignore = command_interfaces_[0].set_value(static_cast<double>(config_.transitions[next_.index].value));
    if (pubs_[next_.index])
    {
      Header msg;
      msg.stamp = time;
      pubs_[next_.index]->try_publish(msg);
    }
    // Prepare for next transition
    if (++next_.index == config_.transitions.size())
    {
      next_.index = 0;
      next_.period++;
    }
    next_.time = config_.transitions[next_.index].time + config_.period * next_.period + config_.zero_offset;
  }
  return return_type::OK;
}

void MultiTriggerController::setMultiWaveform(const SetMultiWaveform::Request &req, SetMultiWaveform::Response &resp)
{
  resp.status_message = checkWaveform(req.waveform);
  resp.success = resp.status_message.empty();
  if (!resp.success)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", resp.status_message.c_str());
    return;
  }
  // ROS 1 resolved the topics in the controller's namespace. Unchanged topics keep their
  // publishers: the camera synchronizer sends the waveforms again every few seconds, and the
  // subscribers would lose timestamps until they found the new publisher.
  MultiWaveform config = req.waveform;
  std::vector<Publisher> pubs(config.transitions.size());
  {
    std::vector<size_t> missing;
    std::vector<Publisher> created(pubs.size());
    const auto topicName = [](const std::string &t) { return t[0] == '/' || t[0] == '~' ? t : "~/" + t; };
    const auto published = [](const std::string &t) { return !t.empty() && t != "-"; };
    std::vector<size_t> from(pubs.size(), pubs.size() + config_.transitions.size());
    std::vector<bool> used(config_.transitions.size(), false);
    // config_ and pubs_ only change here and on_configure, never at the same time: reading them
    // needs no lock.
    for (size_t i = 0; i < pubs.size(); i++)
    {
      if (!published(config.transitions[i].topic))
        continue;
      bool found = false;
      for (size_t k = 0; k < used.size() && !found; k++)
        if (!used[k] && pubs_[k] && config_.transitions[k].topic == config.transitions[i].topic)
        {
          used[k] = found = true;
          from[i] = k;
        }
      if (!found)
        created[i] = std::make_unique<realtime_tools::RealtimePublisher<Header>>(
            get_node()->create_publisher<Header>(topicName(config.transitions[i].topic), 10));
    }
    const WaveformPosition next = nextTransition(config, get_node()->now().seconds());
    waveform_pub_->publish(config);
    std::lock_guard<std::mutex> lock(config_mutex_);
    for (size_t i = 0; i < pubs.size(); i++)
      pubs[i] = from[i] < pubs_.size() ? std::move(pubs_[from[i]]) : std::move(created[i]);
    std::swap(config_, config);
    std::swap(pubs_, pubs);
    next_ = next;
  }
  // The old publishers are destroyed here, after the lock: that joins their threads.
}

}  // namespace controller
