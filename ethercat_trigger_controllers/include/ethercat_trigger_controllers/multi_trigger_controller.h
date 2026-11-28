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

#ifndef ETHERCAT_TRIGGER_CONTROLLERS__MULTI_TRIGGER_CONTROLLER_H_
#define ETHERCAT_TRIGGER_CONTROLLERS__MULTI_TRIGGER_CONTROLLER_H_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/header.hpp>

#include "ethercat_trigger_controllers/msg/multi_waveform.hpp"
#include "ethercat_trigger_controllers/srv/set_multi_waveform.hpp"

/** @class MultiTriggerController
  * @brief Allows complex periodic triggering waveforms through a digital output
  * pin of the motor controller boards.
  *
  * Parameters: digital_output (the <gpio> of the <ros2_control> block), period, zero_offset and the
  * initial transitions as the arrays times, values and topics (strings with spaces in ROS 1; "-":
  * the transition is not published). Transitions are in ROS time, as in ROS 1.
  */

namespace controller
{
//! The next transition of a waveform: transitions[index], at time.
struct WaveformPosition
{
  double time = 0;
  double period = 0;  // number of the period since zero_offset
  size_t index = 0;
};

//! Empty if the waveform is valid, else what is wrong with it.
std::string checkWaveform(const ethercat_trigger_controllers::msg::MultiWaveform &waveform);

//! The first transition of a valid waveform at or after now.
WaveformPosition nextTransition(const ethercat_trigger_controllers::msg::MultiWaveform &waveform, double now);

class MultiTriggerController : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

private:
  using Header = std_msgs::msg::Header;
  using MultiWaveform = ethercat_trigger_controllers::msg::MultiWaveform;
  using SetMultiWaveform = ethercat_trigger_controllers::srv::SetMultiWaveform;
  using Publisher = std::unique_ptr<realtime_tools::RealtimePublisher<Header>>;

  void setMultiWaveform(const SetMultiWaveform::Request &req, SetMultiWaveform::Response &resp);

  std::mutex config_mutex_;  // config_, pubs_ and next_; update() only tries to lock it
  MultiWaveform config_;
  std::vector<Publisher> pubs_;  // per transition, empty for topic "-"
  WaveformPosition next_;

  std::string digital_output_name_;
  rclcpp::Service<SetMultiWaveform>::SharedPtr set_waveform_service_;
  rclcpp::Publisher<MultiWaveform>::SharedPtr waveform_pub_;
};

}  // namespace controller

#endif
