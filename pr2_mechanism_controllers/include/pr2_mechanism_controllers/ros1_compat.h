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
/* The two ROS 1 building blocks the base controller used, reproduced so that the port computes
 * the same numbers: control_toolbox::Pid::computeCommand(error, error_dot, dt) as in Noetic
 * (control_toolbox 1.18, antiwindup off) and filters::MultiChannelTransferFunctionFilter. The
 * ROS 2 control_toolbox Pid clamps and integrates differently.
 */
#ifndef PR2_MECHANISM_CONTROLLERS__ROS1_COMPAT_H
#define PR2_MECHANISM_CONTROLLERS__ROS1_COMPAT_H

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace controller
{

/// Noetic control_toolbox::Pid, computeCommand(error, error_dot, dt) with antiwindup false.
struct Ros1Pid
{
  double p_gain = 0.0, i_gain = 0.0, d_gain = 0.0, i_max = 0.0, i_min = 0.0;
  double i_error = 0.0;

  void reset() { i_error = 0.0; }

  double computeCommand(double error, double error_dot, double dt)
  {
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

/// filters::MultiChannelTransferFunctionFilter<double>: a[0] y[n] = sum b[k] x[n-k] - sum a[k] y[n-k].
class TransferFunctionFilter
{
public:
  bool configure(std::vector<double> a, std::vector<double> b, size_t channels, std::string & error)
  {
    if (a.empty() || b.empty()) {
      error = "transfer function needs a and b";
      return false;
    }
    if (a[0] == 0) {
      error = "a[0] can not equal 0.";
      return false;
    }
    if (a[0] != 1) {
      for (auto & bi : b) bi /= a[0];
      for (size_t i = 1; i < a.size(); i++) a[i] /= a[0];
      a[0] = 1.0;
    }
    a_ = a;
    b_ = b;
    channels_ = channels;
    reset();
    return true;
  }

  /// Like ROS 1's RealtimeCircularBuffer: past samples start out missing (i.e. zero).
  void reset()
  {
    inputs_.assign(b_.size() > 0 ? b_.size() - 1 : 0, std::vector<double>(channels_, 0.0));
    outputs_.assign(a_.size() > 0 ? a_.size() - 1 : 0, std::vector<double>(channels_, 0.0));
    temp_.assign(channels_, 0.0);
  }

  /// In place allowed (data_in may be data_out), as the ROS 1 controller used it.
  void update(const std::vector<double> & data_in, std::vector<double> & data_out)
  {
    temp_ = data_in;
    data_out.resize(channels_);
    for (size_t i = 0; i < channels_; i++) {
      data_out[i] = b_[0] * temp_[i];
      for (size_t row = 1; row <= inputs_.size(); row++) data_out[i] += b_[row] * inputs_[row - 1][i];
      for (size_t row = 1; row <= outputs_.size(); row++) data_out[i] -= a_[row] * outputs_[row - 1][i];
    }
    // Newest first. Rotating swaps the preallocated vectors, so nothing allocates in the loop.
    if (!inputs_.empty()) {
      std::rotate(inputs_.rbegin(), inputs_.rbegin() + 1, inputs_.rend());
      std::copy(temp_.begin(), temp_.end(), inputs_.front().begin());
    }
    if (!outputs_.empty()) {
      std::rotate(outputs_.rbegin(), outputs_.rbegin() + 1, outputs_.rend());
      std::copy(data_out.begin(), data_out.end(), outputs_.front().begin());
    }
  }

private:
  std::vector<double> a_, b_, temp_;
  size_t channels_ = 0;
  std::vector<std::vector<double>> inputs_, outputs_;
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__ROS1_COMPAT_H
