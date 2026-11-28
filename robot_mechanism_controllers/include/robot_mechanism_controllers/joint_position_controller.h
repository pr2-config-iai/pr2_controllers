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

/* ROS 2 port of JointPositionController as a ros2_control controller (calibrate_pr2.py holds
 * joints with it while it calibrates others). The control law is ROS 1's: the position error
 * (shortest angle within the limits for a revolute joint, shortest angle for a continuous one,
 * difference for a prismatic one) through Noetic control_toolbox::Pid (Ros1Pid) with the
 * derivative error 0 - velocity (desired velocity 0). Changes:
 *  - the joint is read from and written to ros2_control interfaces (position, velocity and
 *    calibrated state, effort command) instead of a pr2_mechanism_model JointState;
 *  - the joint must be calibrated: <joint>/calibrated (exported by pr2_ros2_control) is checked on
 *    activation, which fails if it is not 1 (ROS 1 refused to load), and in every update (ROS 1
 *    skipped the update, which left the effort its controller manager had zeroed; here it is set
 *    to 0);
 *  - the command is kept in an atomic (ROS 1 wrote the member from the subscriber thread);
 *  - the "previous update" time starts when the controller is configured (ROS 1: loaded);
 *  - on deactivation the effort is set to 0.
 */
#ifndef ROBOT_MECHANISM_CONTROLLERS__JOINT_POSITION_CONTROLLER_H
#define ROBOT_MECHANISM_CONTROLLERS__JOINT_POSITION_CONTROLLER_H

/**
   @class controller::JointPositionController
   @brief Joint Position Controller

   This class closes the loop around positon using
   a pid loop.

   @section ROS ROS interface

   @param joint Name of the joint to control.
   @param pid Contains the gains for the PID loop around position (pid.p, pid.i, pid.d,
   pid.i_clamp, pid.i_clamp_min, pid.i_clamp_max), as ROS 1 control_toolbox::Pid.

   Subscribes to:

   - @b ~/command (std_msgs/Float64) : The joint position to achieve.

   Publishes:

   - @b ~/state (pr2_controllers_msgs/JointControllerState) :
     Current state of the controller, including pid error and gains.
*/

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <pr2_controllers_msgs/msg/joint_controller_state.hpp>
#include <rclcpp/subscription.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64.hpp>
#include <urdf/model.h>

#include "robot_mechanism_controllers/ros1_pid.h"

namespace controller
{

class JointPositionController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /// Give set position of the joint for next update: revolute (angle) and prismatic (position).
  void setCommand(double cmd) { command_ = cmd; }
  /// Get latest position command to the joint: revolute (angle) and prismatic (position).
  void getCommand(double & cmd) const { cmd = command_; }

  void getGains(double & p, double & i, double & d, double & i_max, double & i_min) const;

private:
  using State = pr2_controllers_msgs::msg::JointControllerState;

  std::string joint_name_;
  urdf::JointConstSharedPtr joint_;
  int loop_count_ = 0;
  bool initialized_ = false;  ///< Whether the first update has set the command to the position.
  std::atomic<double> command_{0.0};  ///< Last commanded position.
  Ros1Pid pid_controller_;  ///< Internal PID controller.
  int64_t last_time_ns_ = 0;
  double dt_ = 0.0;

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_command_;
  rclcpp::Publisher<State>::SharedPtr state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> controller_state_publisher_;
};

}  // namespace controller

#endif  // ROBOT_MECHANISM_CONTROLLERS__JOINT_POSITION_CONTROLLER_H
