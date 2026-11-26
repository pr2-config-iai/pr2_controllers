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

/* ROS 2 port of Pr2GripperController as a ros2_control controller. The control law is ROS 1's: a
 * PD on the gap (pid.p, pid.d; Noetic control_toolbox::Pid, see ros1_compat.h) whose effort is
 * limited to the command's max_effort when that is >= 0. Changes (see the CHANGELOG):
 *  - the joint is read from and written to ros2_control interfaces (position and velocity state,
 *    effort command) instead of a pr2_mechanism_model JointState;
 *  - the command comes in through a RealtimeBuffer instead of a RealtimeBox;
 *  - the joint must be calibrated: <joint>/calibrated (exported by pr2_ros2_control) is checked on
 *    activation, which fails if it is not 1 (ROS 1 refused to load), and in every update (ROS 1
 *    skipped the update; here the effort is set to 0, as ROS 1's controller manager zeroed it);
 *  - on deactivation the effort is set to 0.
 */
#ifndef PR2_MECHANISM_CONTROLLERS__PR2_GRIPPER_CONTROLLER_H
#define PR2_MECHANISM_CONTROLLERS__PR2_GRIPPER_CONTROLLER_H

/**
   @class controller::Pr2GripperController
   @brief Gripper position controller

   @section ROS ROS interface

   @param joint Name of the joint to control (prismatic: the gripper gap).
   @param pid Gains of the position PID (pid.p, pid.i, pid.d, pid.i_clamp), as ROS 1 control_toolbox::Pid.

   Subscribes to:

   - @b ~/command (pr2_controllers_msgs/Pr2GripperCommand) : position to achieve, and the effort
     limit (max_effort < 0: unlimited).

   Publishes (every 10th update):

   - @b ~/state (pr2_controllers_msgs/JointControllerState) :
     Current state of the controller, including pid error and gains.
*/

#include <memory>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>

#include <pr2_controllers_msgs/msg/joint_controller_state.hpp>
#include <pr2_controllers_msgs/msg/pr2_gripper_command.hpp>
#include <pr2_mechanism_controllers/ros1_compat.h>

namespace controller
{

class Pr2GripperController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Command = pr2_controllers_msgs::msg::Pr2GripperCommand;
  using State = pr2_controllers_msgs::msg::JointControllerState;

  std::string joint_name_;
  realtime_tools::RealtimeBuffer<Command> command_buffer_;
  int loop_count_ = 0;
  Ros1Pid pid_;
  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<Command>::SharedPtr sub_command_;
  rclcpp::Publisher<State>::SharedPtr state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> controller_state_publisher_;
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__PR2_GRIPPER_CONTROLLER_H
