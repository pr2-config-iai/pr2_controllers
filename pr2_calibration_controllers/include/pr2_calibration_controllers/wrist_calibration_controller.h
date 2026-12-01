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

/* ROS 2 port of WristCalibrationController as a ros2_control controller (D47). The calibration is
 * ROS 1's, except for the roll search: the flex is driven to the high side until its switch has
 * read high for 1000 cycles, then calibrated across the falling edge in the positive direction; the
 * roll is calibrated across the rising edge in the positive direction, leaving the switch first
 * (MOVING_ROLL_TO_LOW) if it reads high. ROS 1 took the first rising edge after that. Here it
 * must come after at least 90 deg of positive motion with the switch low; otherwise the search goes
 * on to the next low part (D47: the right wrist's flag has gaps of up to 22 deg, the real low part
 * is 181 deg). Both offsets come from the transmission math on "fake" actuators, interpolating
 * the actuator that has no switch. Both joints share one PID (`pid`) in two
 * JointVelocityControllers (with ROS 1's first-update dt). Other changes:
 *  - through pr2_ros2_control's interfaces instead of the mechanism model: commands
 *    <flex_joint>/effort, <roll_joint>/effort, <flex_joint>/calibrated, <roll_joint>/calibrated,
 *    <actuator_l>/zero_offset, <actuator_r>/zero_offset; states <flex_joint>/velocity,
 *    <roll_joint>/velocity, and per actuator actuator_position, calibration_reading and the
 *    latched edge it uses (l: calibration_falling_edge, r: calibration_rising_edge);
 *  - the transmission math is pr2_mechanism_model's WristTransmission's, read from the robot
 *    description (calibration::WristTransmissionMath);
 *  - the joints' reference positions (the URDF edges) are set by pr2_ros2_control (D8);
 *  - "already calibrated" and force_calibration: see JointCalibrationController (calibrate_pr2.py
 *    decides). ROS 1 checked actuator_l's zero offset twice (not actuator_r's); pr2_ros2_control
 *    reports the wrist calibrated only when both offsets are non-zero;
 *  - the previous actuator positions start at 0 (ROS 1 left them uninitialized; they are first
 *    used after the 1000 cycles of MOVING_FLEX_TO_HIGH);
 *  - no ~/roll_velocity/state and ~/flex_velocity/state topics.
 */
#ifndef PR2_CALIBRATION_CONTROLLERS__WRIST_CALIBRATION_CONTROLLER_H
#define PR2_CALIBRATION_CONTROLLERS__WRIST_CALIBRATION_CONTROLLER_H

#include <atomic>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <pr2_controllers_msgs/srv/query_calibration_state.hpp>

#include "pr2_calibration_controllers/ros2_port.h"
#include "robot_mechanism_controllers/joint_velocity_controller.h"

namespace controller
{

class WristCalibrationController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  using QueryCalibrationState = pr2_controllers_msgs::srv::QueryCalibrationState;

  enum { INITIALIZED, BEGINNING, MOVING_FLEX_TO_HIGH, MOVING_FLEX, MOVING_ROLL_TO_LOW, MOVING_ROLL, CALIBRATED };
  std::atomic<int> state_{INITIALIZED};

  rclcpp::Service<QueryCalibrationState>::SharedPtr is_calibrated_srv_;
  calibration::CalibratedPublisher pub_calibrated_;

  double roll_search_velocity_ = 0.0;
  double flex_search_velocity_ = 0.0;
  int countdown_ = 0;

  // Positions of the actuators when the flex/roll optical switches were hit.
  double flex_switch_l_ = 0.0, flex_switch_r_ = 0.0;
  double roll_switch_l_ = 0.0, roll_switch_r_ = 0.0;

  // Roll positions since the switch went low: where the positive motion began, and its maximum.
  double roll_low_start_ = 0.0, roll_low_peak_ = 0.0;

  // Actuator positions in the previous update.
  double prev_actuator_l_position_ = 0.0, prev_actuator_r_position_ = 0.0;

  std::string flex_joint_name_, roll_joint_name_, actuator_l_name_, actuator_r_name_, transmission_name_;
  calibration::WristTransmissionMath transmission_;

  // What ROS 1 wrote to the actuators' zero offsets and the joints' calibrated flags.
  double zero_offset_l_ = 0.0, zero_offset_r_ = 0.0;
  bool calibrated_ = false;

  JointVelocityController vc_flex_, vc_roll_;
};

}  // namespace controller

#endif  // PR2_CALIBRATION_CONTROLLERS__WRIST_CALIBRATION_CONTROLLER_H
