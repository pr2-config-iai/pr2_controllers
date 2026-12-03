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
/*
 * Author: Sachin Chitta and Matthew Piccoli
 */
/* ROS 2 port of Pr2BaseController2 as a ros2_control controller. The control law is ROS 1's:
 * a PD on each caster's steer angle and, per wheel, a P on the wheel speed plus a term for the
 * rolling the caster's steering causes, all as efforts. Changes (see the CHANGELOG):
 *  - joints are read from and written to ros2_control interfaces (position, velocity, effort
 *    state; effort command) instead of pr2_mechanism_model JointStates;
 *  - the command (geometry_msgs/Twist on ~/command, i.e. /base_controller/command) comes in
 *    through a RealtimeBuffer instead of a mutex;
 *  - on activation the command is zero until a new one arrives (ROS 1 kept the last one, within
 *    the timeout), and on deactivation all efforts are set to 0;
 *  - on activation the stored steer angles are the casters' current angles, so the casters stay
 *    where they are until the first command (ROS 1 started from 0 and turned them to 0 or pi;
 *    kept while the port is being tested, may go back to ROS 1's);
 *  - activation needs <caster joint>/calibrated (exported by pr2_ros2_control) to be 1 for every
 *    caster: ROS 1 refused to load with uncalibrated casters;
 *  - the unused per-caster JointVelocityControllers are not created;
 *  - with steering_distance_per_radian > 0 the casters steer for one motion of the base that
 *    turns towards the command per distance commanded (see steering_direction.h) instead of
 *    each for the command at once;
 *  - the feedforward is added to the ramped command for the wheels only, so the casters steer
 *    for the command as sent and the state's command is the command without it (ROS 1 added it
 *    to the command before the ramp), and it can ramp in below feedforward_trans_ramp and
 *    feedforward_rot_ramp (see velocity_feedforward.h).
 */
#ifndef PR2_MECHANISM_CONTROLLERS__PR2_BASE_CONTROLLER2_H
#define PR2_MECHANISM_CONTROLLERS__PR2_BASE_CONTROLLER2_H

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>

#include <pr2_mechanism_controllers/base_kinematics.h>
#include <pr2_mechanism_controllers/msg/base_controller_state2.hpp>
#include <pr2_mechanism_controllers/ros1_compat.h>
#include <pr2_mechanism_controllers/steering_direction.h>
#include <pr2_mechanism_controllers/velocity_feedforward.h>

namespace controller
{

class Pr2BaseController2 : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /// ROS 1 setCommand(): velocity limits, stored for the realtime loop.
  void setCommand(const geometry_msgs::msg::Twist & cmd_vel);
  /// The current (ramped) velocity command.
  geometry_msgs::msg::Twist getCommand() const { return cmd_vel_; }

  BaseKinematics base_kinematics_;

private:
  struct Command
  {
    geometry_msgs::msg::Twist twist;
    uint64_t seq = 0;
  };

  void readJoints();
  void writeJoints();
  void computeJointCommands(const double & dT);
  void computeDesiredCasterSteer(const double & dT);
  void computeDesiredWheelSpeeds(const double & dT);
  geometry_msgs::msg::Twist interpolateCommand(const geometry_msgs::msg::Twist & start,
                                               const geometry_msgs::msg::Twist & end,
                                               const geometry_msgs::msg::Twist & max_rate, const double & dT);
  void publishState(const rclcpp::Time & time);

  std::vector<std::string> caster_names_;
  std::vector<std::string> joint_names_;

  double timeout_ = 1.0;
  double max_translational_velocity_ = 0.5;
  double max_rotational_velocity_ = 10.0;
  double kp_caster_steer_ = 80.0;  // read as in ROS 1, unused there too
  geometry_msgs::msg::Twist max_accel_;
  double state_publish_rate_ = 2.0;
  bool publish_state_ = true;
  double state_publish_time_ = 0.5;

  // Command path: subscription (non-realtime) -> buffer -> update().
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  realtime_tools::RealtimeBuffer<Command> command_buffer_;
  uint64_t cmd_seq_written_ = 0;  // subscription thread only
  uint64_t cmd_seq_read_ = 0;     // realtime thread only
  bool cmd_valid_ = false;        // a command arrived since activation
  rclcpp::Time cmd_received_timestamp_{0, 0, RCL_ROS_TIME};

  /// Input command after the limits (ROS 1 cmd_vel_t_), written by setCommand.
  geometry_msgs::msg::Twist cmd_vel_t_;
  /// Current command, ramped towards desired_vel_ within the acceleration limits.
  geometry_msgs::msg::Twist cmd_vel_;
  geometry_msgs::msg::Twist desired_vel_;

  // The motion all casters steer for (see steering_direction.h).
  SteeringDirection steering_direction_;
  // Added to cmd_vel_ for the wheels only (see velocity_feedforward.h).
  VelocityFeedforward feedforward_;

  std::vector<Ros1Pid> caster_position_pid_;
  std::vector<Ros1Pid> wheel_pid_controllers_;
  TransferFunctionFilter caster_vel_filter_;
  TransferFunctionFilter wheel_vel_filter_;
  std::vector<double> filtered_velocity_;
  std::vector<double> filtered_wheel_velocity_;

  using StatePublisher = realtime_tools::RealtimePublisher<pr2_mechanism_controllers::msg::BaseControllerState2>;
  rclcpp::Publisher<pr2_mechanism_controllers::msg::BaseControllerState2>::SharedPtr state_pub_;
  std::unique_ptr<StatePublisher> state_publisher_;
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__PR2_BASE_CONTROLLER2_H
