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

#ifndef ETHERCAT_TRIGGER_CONTROLLERS__TRIGGER_CONTROLLER_H_
#define ETHERCAT_TRIGGER_CONTROLLERS__TRIGGER_CONTROLLER_H_

#include <memory>
#include <mutex>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/header.hpp>

#include "ethercat_trigger_controllers/srv/set_waveform.hpp"

/** @class TriggerController
  * @brief Allows periodic triggering of cameras through the digital output
  * pin of the motor controller boards.
  *
  * Parameters: actuator (the <gpio> of the <ros2_control> block), rep_rate, phase, duty_cycle,
  * active_low, running, pulsed. There are three operating modes:
  * Constant: (running = 0)
  *   active_low sets the constant output value
  * Pulsed: (running = 1, pulsed = 1)
  *   active_low sets resting output value
  *   With rate rep_rate (Hz), the output is inverted for one cycle. The pulse is delayed using
  *   phase varying from 0 to 1.
  * Rectangular: (running = 1, pulsed = 0)
  *   Rectangular wave with duty cycle set by duty_cycle (0 to 1), rate rep_rate (Hz), goes to
  *   !active_low at instant determined by phase.
  */

namespace controller
{
typedef ethercat_trigger_controllers::srv::SetWaveform::Request trigger_configuration;

class TriggerController : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  //! Convert time to an unrolled phase (in cycles): -config.phase at time 0, then rep_rate per second.
  static double getTick(double t, trigger_configuration const &config)
  {
    return t * config.rep_rate - config.phase;
  }

private:
  using Header = std_msgs::msg::Header;
  using SetWaveform = ethercat_trigger_controllers::srv::SetWaveform;

  std::mutex config_mutex_;        // new_config_; update() only tries to lock it
  trigger_configuration new_config_;
  trigger_configuration config_;   // of update()
  double prev_tick_ = 0;
  bool last_out_ = false;

  std::string actuator_name_;
  rclcpp::Service<SetWaveform>::SharedPtr set_waveform_service_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Header>> rising_edge_pub_, falling_edge_pub_;
};

}  // namespace controller

#endif
