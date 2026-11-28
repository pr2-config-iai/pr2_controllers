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

/* ROS 2 port of GripperCalibrationController as a ros2_control controller (D47). The calibration
 * is ROS 1's: close at `velocity` (JointVelocityController with ROS 1's first-update dt) until the
 * gripper has stood still for 100 cycles, back off for 1000 cycles, close again until still for
 * 500 cycles, and take the actuator position there as its zero offset. Changes:
 *  - through pr2_ros2_control's interfaces: commands <joint>/effort, <joint>/calibrated and
 *    <actuator>/zero_offset; states <joint>/velocity and <actuator>/actuator_position;
 *  - other_joints are checked against the robot description, but not set: <joint>/calibrated
 *    sets the calibrated flag of every joint of the gripper transmission, which includes them;
 *  - "already calibrated" and force_calibration: see JointCalibrationController (calibrate_pr2.py
 *    decides);
 *  - no ~/state topic of the embedded velocity controller.
 */
#ifndef PR2_CALIBRATION_CONTROLLERS__GRIPPER_CALIBRATION_CONTROLLER_H
#define PR2_CALIBRATION_CONTROLLERS__GRIPPER_CALIBRATION_CONTROLLER_H

#include <atomic>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <pr2_controllers_msgs/srv/query_calibration_state.hpp>

#include "pr2_calibration_controllers/ros2_port.h"
#include "robot_mechanism_controllers/joint_velocity_controller.h"

namespace controller
{

class GripperCalibrationController : public controller_interface::ControllerInterface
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

  enum { INITIALIZED, BEGINNING, STARTING, CLOSING, BACK_OFF, CLOSING_SLOWLY, CALIBRATED };
  std::atomic<int> state_{INITIALIZED};
  int count_ = 0;
  int stop_count_ = 0;

  rclcpp::Service<QueryCalibrationState>::SharedPtr is_calibrated_srv_;
  calibration::CalibratedPublisher pub_calibrated_;

  double search_velocity_ = 0.0;
  std::string joint_name_, actuator_name_;
  std::vector<std::string> other_joints_;
  double stopped_velocity_tolerance_ = 0.0001;

  // What ROS 1 wrote to the actuator's zero offset and the joints' calibrated flags.
  double zero_offset_ = 0.0;
  bool calibrated_ = false;

  JointVelocityController vc_;  // The joint velocity controller used to sweep the joint.
};

}  // namespace controller

#endif  // PR2_CALIBRATION_CONTROLLERS__GRIPPER_CALIBRATION_CONTROLLER_H
