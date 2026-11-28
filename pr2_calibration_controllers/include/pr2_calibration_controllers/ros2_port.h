/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Institute for Artificial Intelligence, University of Bremen.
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
 *   * Neither the name of the copyright holder nor the names of its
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
 */
/* What the ROS 2 calibration controllers need in place of ROS 1's pr2_mechanism_model objects:
 *  - the actuator and transmission names of the robot description (ROS 1 looked them up in the
 *    mechanism model and refused to load when one was missing);
 *  - the WristTransmission position math, for WristCalibrationController's "fake" actuators and
 *    joints (pr2_mechanism_model's WristTransmission::propagatePosition and
 *    propagatePositionBackwards with reference positions 0, as the fake JointStates had);
 *  - the ROS 1 "calibrated" topic, published at most every 0.5 s once calibrated;
 *  - the <actuator>/... and <joint>/... interface names that pr2_ros2_control exports.
 */
#ifndef PR2_CALIBRATION_CONTROLLERS__ROS2_PORT_H
#define PR2_CALIBRATION_CONTROLLERS__ROS2_PORT_H

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/empty.hpp>

namespace controller
{
namespace calibration
{

/// Whether the robot description has a <transmission name="name">.
bool hasTransmission(const std::string & urdf, const std::string & name);

/// Whether an actuator of that name appears in any transmission of the robot description.
bool hasActuator(const std::string & urdf, const std::string & name);

/// pr2_mechanism_model::WristTransmission's position math (actuators RIGHT_MOTOR, LEFT_MOTOR;
/// joints FLEX_JOINT, ROLL_JOINT), with the joints' reference positions 0.
struct WristTransmissionMath
{
  enum { RIGHT_MOTOR, LEFT_MOTOR };
  enum { FLEX_JOINT, ROLL_JOINT };
  double actuator_reduction[2] = {0.0, 0.0};
  double joint_reduction[2] = {0.0, 0.0};
  double joint_offset[2] = {0.0, 0.0};

  /// Reads <transmission name="name"> (rightActuator, leftActuator, flexJoint, rollJoint and their
  /// mechanicalReduction and offset attributes) like WristTransmission::initXml.
  bool parse(const std::string & urdf, const std::string & name, std::string & error);

  void propagatePosition(const double as[2], double js[2]) const;
  void propagatePositionBackwards(const double js[2], double as[2]) const;
};

/// ROS 1's "calibrated" topic: std_msgs/Empty, at most every 0.5 s of robot time.
class CalibratedPublisher
{
public:
  void init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node);
  void publish(const rclcpp::Time & time);

private:
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Empty>> rt_pub_;
  int64_t last_publish_time_ns_ = 0;  // ROS 1 last_publish_time_(0)
};

/// A state interface's value, NaN when it has none.
inline double value(const hardware_interface::LoanedStateInterface & si)
{
  return si.get_optional().value_or(std::numeric_limits<double>::quiet_NaN());
}

}  // namespace calibration
}  // namespace controller

#endif  // PR2_CALIBRATION_CONTROLLERS__ROS2_PORT_H
