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

/* ROS 2 port of JointCalibrationController as a ros2_control controller (D47). The calibration is
 * ROS 1's: a JointVelocityController (robot_mechanism_controllers, with ROS 1's first-update dt)
 * searches the switch at `velocity` (positive for a rising edge, negative for a falling one); the
 * actuator's zero offset becomes the switch's latched rising-edge position. Changes:
 *  - ROS 1 worked on the mechanism model; here, through pr2_ros2_control's interfaces:
 *    commands <joint>/effort, <joint>/calibrated (JointState::calibrated_) and
 *    <actuator>/zero_offset; states <joint>/position, <joint>/velocity,
 *    <actuator>/calibration_reading and <actuator>/calibration_rising_edge;
 *  - the joint's reference position (the URDF edge) is set by pr2_ros2_control for every
 *    calibrated joint when it starts (D8), not by this controller;
 *  - "already calibrated" (a non-zero zero offset at load) and force_calibration are decided by
 *    calibrate_pr2.py from <joint>/calibrated, because a ros2_control controller cannot read
 *    interfaces before it is active; ~/is_calibrated answers for the active controller as before;
 *  - after "Joint hit the falling edge instead of the rising edge" ROS 1 slept 1 s in the realtime
 *    loop (which stalled the whole robot); here the controller waits 1 s of update time with zero
 *    effort and then begins again;
 *  - countdown_ starts at 0 (ROS 1 left it uninitialized);
 *  - ROS 1's embedded velocity controller also published ~/state; it does not here.
 */
#ifndef PR2_CALIBRATION_CONTROLLERS__JOINT_CALIBRATION_CONTROLLER_H
#define PR2_CALIBRATION_CONTROLLERS__JOINT_CALIBRATION_CONTROLLER_H

#include <atomic>
#include <cstdint>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <pr2_controllers_msgs/srv/query_calibration_state.hpp>

#include "pr2_calibration_controllers/ros2_port.h"
#include "robot_mechanism_controllers/joint_velocity_controller.h"

namespace controller
{

class JointCalibrationController : public controller_interface::ControllerInterface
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

  rclcpp::Service<QueryCalibrationState>::SharedPtr is_calibrated_srv_;
  calibration::CalibratedPublisher pub_calibrated_;

  enum { INITIALIZED, BEGINNING, MOVING_TO_LOW, MOVING_TO_HIGH, CALIBRATED, WAITING };
  std::atomic<int> state_{INITIALIZED};
  int countdown_ = 0;
  int64_t wait_until_ns_ = 0;  // WAITING: begin again at this time

  double search_velocity_ = 0.0;
  double original_position_ = 0.0;

  std::string joint_name_, actuator_name_, transmission_name_;
  double zero_offset_ = 0.0;  // what ROS 1 wrote to actuator_->state_.zero_offset_
  bool calibrated_ = false;   // what ROS 1 wrote to joint_->calibrated_

  JointVelocityController vc_;  // The joint velocity controller used to sweep the joint.
};

}  // namespace controller

#endif  // PR2_CALIBRATION_CONTROLLERS__JOINT_CALIBRATION_CONTROLLER_H
