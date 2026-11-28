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
/* Noetic control_toolbox::Pid (1.18/1.19, antiwindup off), reproduced so that the ported
 * controllers compute the same numbers as ROS 1. The ROS 2 control_toolbox Pid integrates and
 * clamps differently (it clamps the integral itself; ROS 1 lets i_error grow and clamps only the
 * i term). Used by robot_mechanism_controllers, pr2_mechanism_controllers (ros1_compat.h) and
 * pr2_calibration_controllers. Moved here from pr2_mechanism_controllers/ros1_compat.h, which
 * includes it.
 */
#ifndef ROBOT_MECHANISM_CONTROLLERS__ROS1_PID_H
#define ROBOT_MECHANISM_CONTROLLERS__ROS1_PID_H

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace controller
{

/// Noetic control_toolbox::Pid with antiwindup false.
struct Ros1Pid
{
  double p_gain = 0.0, i_gain = 0.0, d_gain = 0.0, i_max = 0.0, i_min = 0.0;
  double i_error = 0.0;
  // Only computeCommand(error, dt) uses these (the derivative from the error difference).
  double p_error_last = 0.0, d_error = 0.0;
  bool valid_p_error_last = false;

  /// As Pid::reset(): clears the integral and the derivative history.
  void reset()
  {
    i_error = 0.0;
    p_error_last = 0.0;
    d_error = 0.0;
    valid_p_error_last = false;
  }

  /// Pid::computeCommand(error, error_dot, dt).
  double computeCommand(double error, double error_dot, double dt)
  {
    d_error = error_dot;
    if (dt == 0.0 || std::isnan(error) || std::isinf(error) || std::isnan(error_dot) || std::isinf(error_dot)) {
      return 0.0;
    }
    double p_term = p_gain * error;
    i_error += dt * error;
    double i_term = std::clamp(i_gain * i_error, i_min, i_max);
    double d_term = d_gain * error_dot;
    return p_term + i_term + d_term;
  }

  /**
   * Pid::computeCommand(error, dt): the error derivative is the difference to the previous error
   * over dt, or the last derivative on the first call (0 after a reset).
   */
  double computeCommand(double error, double dt)
  {
    if (dt == 0.0 || std::isnan(error) || std::isinf(error)) {
      return 0.0;
    }
    double error_dot = d_error;
    if (dt > 0.0) {
      if (valid_p_error_last) {
        error_dot = (error - p_error_last) / dt;
      }
      p_error_last = error;
      valid_p_error_last = true;
    }
    return computeCommand(error, error_dot, dt);
  }

  /**
   * Reads <prefix>.p, .i, .d, .i_clamp and, if given, .i_clamp_min/.i_clamp_max like ROS 1's
   * Pid::init(NodeHandle). Returns false without a p gain, as ROS 1 did.
   */
  bool init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & prefix)
  {
    auto get = [&](const std::string & name, double def, bool & present) {
      const std::string full = prefix + "." + name;
      if (!node->has_parameter(full)) {
        // Untyped, so that an absent gain stays "not set" and 100 and 100.0 both work.
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.dynamic_typing = true;
        node->declare_parameter(full, rclcpp::ParameterValue(), descriptor);
      }
      rclcpp::Parameter p;
      present = node->get_parameter(full, p) && p.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET;
      if (!present) {
        return def;
      }
      return p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? static_cast<double>(p.as_int()) : p.as_double();
    };
    bool has_p, unused, has_min, has_max;
    p_gain = get("p", 0.0, has_p);
    if (!has_p) {
      return false;
    }
    i_gain = get("i", 0.0, unused);
    d_gain = get("d", 0.0, unused);
    double i_clamp = get("i_clamp", 0.0, unused);
    i_max = std::abs(i_clamp);
    i_min = -std::abs(i_clamp);
    // Noetic Pid::init forces the signs: i_min = -|i_clamp_min|, i_max = |i_clamp_max|.
    double v = get("i_clamp_min", i_min, has_min);
    if (has_min) i_min = -std::abs(v);
    v = get("i_clamp_max", i_max, has_max);
    if (has_max) i_max = std::abs(v);
    reset();
    return true;
  }
};

}  // namespace controller

#endif  // ROBOT_MECHANISM_CONTROLLERS__ROS1_PID_H
