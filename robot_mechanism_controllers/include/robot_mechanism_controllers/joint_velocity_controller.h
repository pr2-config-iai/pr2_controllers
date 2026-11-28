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

/* ROS 2 port of JointVelocityController, as the building block the calibration controllers embed
 * (ROS 1's JointCalibrationController, WristCalibrationController, GripperCalibrationController and,
 * through CasterController, CasterCalibrationController each held one and called setCommand() and
 * update()). The control law is ROS 1's: effort = pid.computeCommand(command - velocity, dt) with
 * Noetic control_toolbox::Pid (Ros1Pid). Changes:
 *  - not a controller of its own (not a plugin): the owning controller reads the joint velocity
 *    from its state interface, passes it in, and writes the returned effort to the joint's effort
 *    command interface (ROS 1 added it to JointState::commanded_effort_, which the controller
 *    manager had zeroed before);
 *  - no ~/command subscription and no ~/state publisher (the owners never used them).
 *
 * Kept from ROS 1, on purpose: init(node, prefix) does not set the time of the "previous" update,
 * exactly like ROS 1's init(robot, NodeHandle), which the calibration controllers used. Their first
 * update() therefore runs with dt = the time since 0, i.e. since the epoch (about 1.7e9 s, ROS 1's
 * robot time was ros::Time::now()), so i_error starts at dt * (command - velocity). Unless the
 * velocity is exactly the command in that first sample, the i term sits at +-i_clamp until the
 * controller is unloaded. Only init(pid, now) (ROS 1's init(robot, joint, pid)) starts the time at
 * the current update time.
 */
#ifndef ROBOT_MECHANISM_CONTROLLERS__JOINT_VELOCITY_CONTROLLER_H
#define ROBOT_MECHANISM_CONTROLLERS__JOINT_VELOCITY_CONTROLLER_H

#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "robot_mechanism_controllers/ros1_pid.h"

namespace controller
{

class JointVelocityController
{
public:
  /// ROS 1 init(robot, NodeHandle n): the gains from <prefix>.p, .i, ... (n's "pid" namespace).
  /// The previous update time stays 0 (see above). False without a p gain.
  bool init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & pid_prefix);

  /// ROS 1 init(robot, joint_name, pid): these gains, previous update time = now.
  void init(const Ros1Pid & pid, const rclcpp::Time & now);

  /// ROS 1 starting(): command 0, PID reset. (The calibration controllers never called it.)
  void starting();

  /// Velocity to achieve.
  void setCommand(double cmd) { command_ = cmd; }
  void getCommand(double & cmd) const { cmd = command_; }

  /// ROS 1 update(): returns the effort for the joint, given its measured velocity.
  double update(const rclcpp::Time & time, double velocity);

  double command_ = 0.0;  ///< Last commanded velocity.

private:
  Ros1Pid pid_controller_;
  int64_t last_time_ns_ = 0;  ///< ROS 1 last_time_(0)
};

}  // namespace controller

#endif  // ROBOT_MECHANISM_CONTROLLERS__JOINT_VELOCITY_CONTROLLER_H
