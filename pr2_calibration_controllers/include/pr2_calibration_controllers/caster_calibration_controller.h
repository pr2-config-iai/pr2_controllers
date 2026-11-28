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

/* ROS 2 port of CasterCalibrationController as a ros2_control controller (D47). The calibration is
 * ROS 1's: the caster turns towards the switch's other state (negative if it reads high, else
 * positive) at `velocity`, through ROS 1's CasterController (a steer velocity loop with caster_pid
 * and two wheel velocity loops with wheel_pid that roll the wheels along, all with ROS 1's
 * first-update dt); the zero offset is the latched edge position (rising if it now reads high,
 * else falling). After 6 s without a switch change it pulses 4x the velocity (ROS 1's "unstick"
 * hack). Changes:
 *  - through pr2_ros2_control's interfaces: commands <caster>/effort, <wheel_l>/effort,
 *    <wheel_r>/effort, their <joint>/calibrated and <actuator>/zero_offset; states
 *    <caster>/position, <caster>/velocity, the wheels' velocity, <actuator>/calibration_reading,
 *    <actuator>/calibration_rising_edge and <actuator>/calibration_falling_edge;
 *  - CasterController is embedded here (ROS 1: pr2_mechanism_controllers, not ported), without its
 *    ~/steer and ~/drive subscriptions;
 *  - after a wrong transition ROS 1 slept 1 s in the realtime loop; here the controller waits 1 s
 *    with zero effort and then begins again (as JointCalibrationController);
 *  - "already calibrated" and force_calibration: see JointCalibrationController.
 */
#ifndef PR2_CALIBRATION_CONTROLLERS__CASTER_CALIBRATION_CONTROLLER_H
#define PR2_CALIBRATION_CONTROLLERS__CASTER_CALIBRATION_CONTROLLER_H

#include <atomic>
#include <cstdint>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <pr2_controllers_msgs/srv/query_calibration_state.hpp>

#include "pr2_calibration_controllers/ros2_port.h"
#include "robot_mechanism_controllers/joint_velocity_controller.h"

namespace controller
{

/// ROS 1 pr2_mechanism_controllers::CasterController, as CasterCalibrationController used it.
class CasterController
{
public:
  static const double WHEEL_RADIUS;
  static const double WHEEL_OFFSET;

  /// Gains from caster_pid.* and wheel_pid.* (ROS 1 init(robot, NodeHandle)).
  bool init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node);

  /// Efforts for the caster and the two wheels, from their velocities.
  void update(const rclcpp::Time & time, double caster_velocity, double wheel_l_velocity, double wheel_r_velocity,
              double & caster_effort, double & wheel_l_effort, double & wheel_r_effort);

  double steer_velocity_ = 0.0;
  double drive_velocity_ = 0.0;

private:
  JointVelocityController caster_vel_, wheel_l_vel_, wheel_r_vel_;
};

class CasterCalibrationController : public controller_interface::ControllerInterface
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

  enum { INITIALIZED, BEGINNING, MOVING, CALIBRATED, WAITING };
  std::atomic<int> state_{INITIALIZED};
  int64_t wait_until_ns_ = 0;  // WAITING: begin again at this time

  double search_velocity_ = 0.0;
  bool original_switch_state_ = false;
  double original_position_ = 0.0;
  int64_t beginning_ns_ = 0;
  int unstick_iter_ = 0;

  std::string joint_name_, wheel_l_joint_name_, wheel_r_joint_name_, actuator_name_, transmission_name_;

  // What ROS 1 wrote to the actuator's zero offset and the joints' calibrated flags.
  double zero_offset_ = 0.0;
  bool calibrated_ = false;

  CasterController cc_;

  rclcpp::Service<QueryCalibrationState>::SharedPtr is_calibrated_srv_;
  calibration::CalibratedPublisher pub_calibrated_;
};

}  // namespace controller

#endif  // PR2_CALIBRATION_CONTROLLERS__CASTER_CALIBRATION_CONTROLLER_H
