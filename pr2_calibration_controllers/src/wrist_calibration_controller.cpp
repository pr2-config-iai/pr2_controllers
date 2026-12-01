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

/*
 * Author: Stuart Glaser
 *
 * ROS 2 port, see wrist_calibration_controller.h. update() is ROS 1's, except the roll search (D47).
 */

#include "pr2_calibration_controllers/wrist_calibration_controller.h"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace controller
{

namespace
{
// Interface order (command_ and state_interface_configuration).
constexpr size_t CMD_FLEX_EFFORT = 0, CMD_ROLL_EFFORT = 1, CMD_FLEX_CALIBRATED = 2, CMD_ROLL_CALIBRATED = 3,
                 CMD_L_ZERO_OFFSET = 4, CMD_R_ZERO_OFFSET = 5;
constexpr size_t FLEX_VELOCITY = 0, ROLL_VELOCITY = 1, L_POSITION = 2, R_POSITION = 3, L_READING = 4, R_READING = 5,
                 L_FALLING_EDGE = 6, R_RISING_EDGE = 7;

// The roll's rising edge only counts after the switch has read low over this much positive motion
// (rad). Measured (D47): the real low part is 181 deg on both wrists, the gaps in the right wrist's
// flag are at most 22 deg.
constexpr double kMinRollLowTravel = M_PI / 2;
// Moving back further than this (rad) starts that motion again; less is encoder noise.
constexpr double kRollReverseTolerance = 0.01;
}  // namespace

controller_interface::CallbackReturn WristCalibrationController::on_init()
{
  try {
    for (const char * name : {"roll_joint", "flex_joint", "actuator_l", "actuator_r", "transmission"}) {
      auto_declare<std::string>(name, "");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WristCalibrationController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  auto logger = node->get_logger();
  const char * ns = node->get_fully_qualified_name();
  const std::string & description = get_robot_description();
  urdf::Model model;
  if (!model.initString(description)) {
    RCLCPP_ERROR(logger, "Could not parse the robot description (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  auto get_double = [&](const std::string & name, double & out) {
    if (!node->has_parameter(name)) {
      node->declare_parameter(name, rclcpp::ParameterValue(),
                              rcl_interfaces::msg::ParameterDescriptor().set__dynamic_typing(true));
    }
    rclcpp::Parameter p;
    if (!node->get_parameter(name, p) || p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      return false;
    }
    out = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? p.as_int() : p.as_double();
    return true;
  };

  // Joints
  auto get_joint = [&](const char * param, std::string & name, urdf::JointConstSharedPtr & joint) {
    name = node->get_parameter(param).as_string();
    const std::string which = std::string(param).substr(0, std::string(param).find('_'));
    if (name.empty()) {
      RCLCPP_ERROR(logger, "No %s joint given (namespace: %s)", which.c_str(), ns);
      return false;
    }
    if (!(joint = model.getJoint(name))) {
      RCLCPP_ERROR(logger, "Could not find %s joint \"%s\" (namespace: %s)", which.c_str(), name.c_str(), ns);
      return false;
    }
    if (!joint->calibration) {
      RCLCPP_ERROR(logger, "Joint \"%s\" has no calibration reference position specified (namespace: %s)",
                   name.c_str(), ns);
      return false;
    }
    return true;
  };
  urdf::JointConstSharedPtr roll_joint, flex_joint;
  if (!get_joint("roll_joint", roll_joint_name_, roll_joint) || !get_joint("flex_joint", flex_joint_name_, flex_joint)) {
    return controller_interface::CallbackReturn::ERROR;
  }

  // Search velocities and the checks of the calibration fields, as ROS 1 (roll first, then flex).
  auto check = [&](const urdf::JointConstSharedPtr & joint, const char * param, double & velocity) {
    if (!get_double(param, velocity)) {
      RCLCPP_ERROR(logger, "No %s given (namespace: %s)", param, ns);
      return false;
    }
    if (!joint->calibration->falling && !joint->calibration->rising) {
      RCLCPP_ERROR(logger, "No rising or falling edge is specified for calibration of joint %s. Note that the reference_position is not used any more", joint->name.c_str());
      return false;
    }
    if (joint->calibration->falling && joint->calibration->rising && joint->type != urdf::Joint::CONTINUOUS) {
      RCLCPP_ERROR(logger, "Both rising and falling edge are specified for non-continuous joint %s. This is not supported.", joint->name.c_str());
      return false;
    }
    if (velocity < 0) {
      velocity *= -1;
      RCLCPP_ERROR(logger, "Negative search velocity is not supported for joint %s. Making the search velocity positve.", joint->name.c_str());
    }
    return true;
  };
  if (!check(roll_joint, "roll_velocity", roll_search_velocity_) || !check(flex_joint, "flex_velocity", flex_search_velocity_)) {
    return controller_interface::CallbackReturn::ERROR;
  }

  // Actuators
  for (auto [param, name] : {std::pair<const char *, std::string *>{"actuator_l", &actuator_l_name_},
                             std::pair<const char *, std::string *>{"actuator_r", &actuator_r_name_}}) {
    *name = node->get_parameter(param).as_string();
    if (name->empty()) {
      RCLCPP_ERROR(logger, "No %s given (namespace: %s)", param, ns);
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!calibration::hasActuator(description, *name)) {
      RCLCPP_ERROR(logger, "Could not find actuator \"%s\" (namespace: %s)", name->c_str(), ns);
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  calibrated_ = false;
  state_ = INITIALIZED;

  // Transmission
  transmission_name_ = node->get_parameter("transmission").as_string();
  if (transmission_name_.empty()) {
    RCLCPP_ERROR(logger, "No transmission given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  std::string error;
  if (!transmission_.parse(description, transmission_name_, error)) {
    RCLCPP_ERROR(logger, "Could not find transmission \"%s\" (namespace: %s): %s", transmission_name_.c_str(), ns,
                 error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  // The velocity controllers of both joints use the gains in "pid".
  if (!vc_roll_.init(node, "pid") || !vc_flex_.init(node, "pid")) {
    RCLCPP_ERROR(logger, "No p gain specified for pid. Namespace: %s.pid", ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  // advertise service to check calibration
  is_calibrated_srv_ = node->create_service<QueryCalibrationState>(
    "~/is_calibrated", [this](const std::shared_ptr<QueryCalibrationState::Request>,
                              std::shared_ptr<QueryCalibrationState::Response> resp) {
      RCLCPP_DEBUG(get_node()->get_logger(), "Is calibrated service %d", state_ == CALIBRATED);
      resp->is_calibrated = (state_ == CALIBRATED);
    });

  // "Calibrated" topic
  pub_calibrated_.init(node);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration WristCalibrationController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {flex_joint_name_ + "/effort", roll_joint_name_ + "/effort", flex_joint_name_ + "/calibrated",
           roll_joint_name_ + "/calibrated", actuator_l_name_ + "/zero_offset", actuator_r_name_ + "/zero_offset"}};
}

controller_interface::InterfaceConfiguration WristCalibrationController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {flex_joint_name_ + "/velocity", roll_joint_name_ + "/velocity", actuator_l_name_ + "/actuator_position",
           actuator_r_name_ + "/actuator_position", actuator_l_name_ + "/calibration_reading",
           actuator_r_name_ + "/calibration_reading", actuator_l_name_ + "/calibration_falling_edge",
           actuator_r_name_ + "/calibration_rising_edge"}};
}

controller_interface::CallbackReturn WristCalibrationController::on_activate(const rclcpp_lifecycle::State &)
{
  // ROS 1 starting()
  state_ = INITIALIZED;
  zero_offset_r_ = 0.0;
  zero_offset_l_ = 0.0;
  calibrated_ = false;
  (void)command_interfaces_[CMD_FLEX_EFFORT].set_value(0.0);
  (void)command_interfaces_[CMD_ROLL_EFFORT].set_value(0.0);
  (void)command_interfaces_[CMD_FLEX_CALIBRATED].set_value(0.0);
  (void)command_interfaces_[CMD_ROLL_CALIBRATED].set_value(0.0);
  (void)command_interfaces_[CMD_L_ZERO_OFFSET].set_value(zero_offset_l_);
  (void)command_interfaces_[CMD_R_ZERO_OFFSET].set_value(zero_offset_r_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WristCalibrationController::on_deactivate(const rclcpp_lifecycle::State &)
{
  (void)command_interfaces_[CMD_FLEX_EFFORT].set_value(0.0);
  (void)command_interfaces_[CMD_ROLL_EFFORT].set_value(0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type WristCalibrationController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  // Flex optical switch is connected to actuator_l
  // Roll optical switch is connected to actuator_r
  const double actuator_l_position = calibration::value(state_interfaces_[L_POSITION]);
  const double actuator_r_position = calibration::value(state_interfaces_[R_POSITION]);
  const bool actuator_l_reading = calibration::value(state_interfaces_[L_READING]) >= 0.5;
  const bool actuator_r_reading = calibration::value(state_interfaces_[R_READING]) >= 0.5;
  auto logger = get_node()->get_logger();
  const char * ns = get_node()->get_fully_qualified_name();

  // The (uncalibrated) roll position, for the travel with the switch low. From the transmission,
  // because the roll's actuator also moves with the flex.
  double roll_as[2], roll_js[2];
  roll_as[calibration::WristTransmissionMath::LEFT_MOTOR] = actuator_l_position;
  roll_as[calibration::WristTransmissionMath::RIGHT_MOTOR] = actuator_r_position;
  transmission_.propagatePosition(roll_as, roll_js);
  const double roll_position = roll_js[calibration::WristTransmissionMath::ROLL_JOINT];

  switch (state_) {
    case INITIALIZED:
      zero_offset_l_ = 0;
      zero_offset_r_ = 0;
      calibrated_ = false;
      vc_flex_.setCommand(0);
      vc_roll_.setCommand(0);
      state_ = BEGINNING;
      break;
    case BEGINNING:
      vc_roll_.setCommand(0);
      // Because of the huge hysteresis on the wrist flex calibration sensor, we want to move towards the
      // high side for a long period of time, regardless of which side we start on
      countdown_ = 1000;
      if (actuator_l_reading)
        state_ = MOVING_FLEX_TO_HIGH;
      else
        state_ = MOVING_FLEX_TO_HIGH;
      break;
    case MOVING_FLEX_TO_HIGH:
      vc_flex_.setCommand(-flex_search_velocity_);

      if (actuator_l_reading) {
        if (--countdown_ <= 0)
          state_ = MOVING_FLEX;
      } else
        countdown_ = 1000;
      break;
    case MOVING_FLEX: {
      // Calibrates across the falling edge in the positive joint direction.
      vc_flex_.setCommand(flex_search_velocity_);
      if (actuator_l_reading == false) {
        flex_switch_l_ = calibration::value(state_interfaces_[L_FALLING_EDGE]);

        // But where was actuator_r at the transition?  Unfortunately,
        // actuator_r is not connected to the flex joint's optical
        // switch, so we don't know directly.  Instead, we estimate
        // actuator_r's position based on the switch position of
        // actuator_l.
        double dl = actuator_l_position - prev_actuator_l_position_;
        double dr = actuator_r_position - prev_actuator_r_position_;
        double k = (flex_switch_l_ - prev_actuator_l_position_) / dl;
        if (dl == 0) {
          // This might be a serious hardware failure, so we're going to break realtime.
          RCLCPP_WARN(logger, "Left actuator (flex joint) didn't move even though the calibration flag tripped.  "
                              "This may indicate an encoder problem. (namespace: %s", ns);
          k = 0.5;
        } else if (!(0 <= k && k <= 1)) {
          // This is really serious, so we're going to break realtime to report it.
          RCLCPP_ERROR(logger, "k = %.4lf is outside of [0,1].  This probably indicates a hardware failure "
                               "on the left actuator or the flex joint.  dl = %.4lf, dr = %.4lf, prev = %.4lf.  "
                               "Broke realtime to report (namespace: %s)",
                       k, dl, dr, prev_actuator_l_position_, ns);
          state_ = INITIALIZED;
          break;
        }

        flex_switch_r_ = k * dr + prev_actuator_r_position_;

        // Now we calibrate the roll joint
        vc_flex_.setCommand(0);
        roll_low_start_ = roll_low_peak_ = roll_position;
        if (actuator_r_reading)
          state_ = MOVING_ROLL_TO_LOW;
        else
          state_ = MOVING_ROLL;
      }
      break;
    }
    case MOVING_ROLL_TO_LOW:
      vc_roll_.setCommand(roll_search_velocity_);
      if (actuator_r_reading == false) {
        roll_low_start_ = roll_low_peak_ = roll_position;
        state_ = MOVING_ROLL;
      }
      break;
    case MOVING_ROLL: {
      // Calibrates across the rising edge in the positive joint direction.
      vc_roll_.setCommand(roll_search_velocity_);
      // Not in ROS 1 (D47): only after enough positive motion with the switch low. Otherwise it is
      // the end of a gap in the flag, switch noise, or the falling edge crossed backwards.
      if (roll_position < roll_low_peak_ - kRollReverseTolerance)
        roll_low_start_ = roll_low_peak_ = roll_position;
      roll_low_peak_ = std::max(roll_low_peak_, roll_position);
      if (actuator_r_reading && roll_position - roll_low_start_ < kMinRollLowTravel) {
        state_ = MOVING_ROLL_TO_LOW;
        break;
      }
      if (actuator_r_reading) {
        roll_switch_r_ = calibration::value(state_interfaces_[R_RISING_EDGE]);

        // See corresponding comment above.
        double dl = actuator_l_position - prev_actuator_l_position_;
        double dr = actuator_r_position - prev_actuator_r_position_;
        double k = (roll_switch_r_ - prev_actuator_r_position_) / dr;
        if (dr == 0) {
          // This might be a serious hardware failure, so we're going to break realtime.
          RCLCPP_WARN(logger, "Right actuator (roll joint) didn't move even though the calibration flag tripped.  "
                              "This may indicate an encoder problem. (namespace: %s", ns);
          k = 0.5;
        } else if (!(0 <= k && k <= 1)) {
          // This is really serious, so we're going to break realtime to report it.
          RCLCPP_ERROR(logger, "k = %.4lf is outside of [0,1].  This probably indicates a hardware failure "
                               "on the right actuator or the roll joint.  dl = %.4lf, dr = %.4lf, prev = %.4lf.  "
                               "Broke realtime to report (namespace: %s)",
                       k, dl, dr, prev_actuator_r_position_, ns);
          state_ = INITIALIZED;
          break;
        }
        roll_switch_l_ = k * dl + prev_actuator_l_position_;

        //----------------------------------------------------------------------
        //       Calibration computation
        //----------------------------------------------------------------------

        // At this point, we know the actuator positions when the
        // optical switches were hit.  Now we compute the actuator
        // positions when the joints should be at 0.

        const int LEFT_MOTOR = calibration::WristTransmissionMath::LEFT_MOTOR;
        const int RIGHT_MOTOR = calibration::WristTransmissionMath::RIGHT_MOTOR;
        const int FLEX_JOINT = calibration::WristTransmissionMath::FLEX_JOINT;
        const int ROLL_JOINT = calibration::WristTransmissionMath::ROLL_JOINT;
        double fake_as[2], fake_js[2];

        // Finds the (uncalibrated) joint position where the flex optical switch triggers
        fake_as[LEFT_MOTOR] = flex_switch_l_;
        fake_as[RIGHT_MOTOR] = flex_switch_r_;
        transmission_.propagatePosition(fake_as, fake_js);
        double flex_joint_switch = fake_js[FLEX_JOINT];

        // Finds the (uncalibrated) joint position where the roll optical switch triggers
        fake_as[LEFT_MOTOR] = roll_switch_l_;
        fake_as[RIGHT_MOTOR] = roll_switch_r_;
        transmission_.propagatePosition(fake_as, fake_js);
        double roll_joint_switch = fake_js[ROLL_JOINT];

        // Finds the (uncalibrated) joint position at the desired zero
        fake_js[FLEX_JOINT] = flex_joint_switch;
        fake_js[ROLL_JOINT] = roll_joint_switch;

        // Determines the actuator zero position from the desired joint zero positions
        transmission_.propagatePositionBackwards(fake_js, fake_as);
        if (std::isnan(fake_as[LEFT_MOTOR]) || std::isnan(fake_as[RIGHT_MOTOR])) {
          RCLCPP_ERROR(logger, "Restarting calibration because a computed offset was NaN. If this happens "
                               "repeatedly it may indicate a hardware failure.  (namespace: %s)", ns);
          state_ = INITIALIZED;
          break;
        }
        zero_offset_l_ = fake_as[LEFT_MOTOR];
        zero_offset_r_ = fake_as[RIGHT_MOTOR];

        calibrated_ = true;
        state_ = CALIBRATED;

        vc_flex_.setCommand(0);
        vc_roll_.setCommand(0);
      }

      break;
    }
    case CALIBRATED:
      pub_calibrated_.publish(time);
      break;
  }

  double flex_effort = 0.0, roll_effort = 0.0;
  if (state_ != CALIBRATED) {
    flex_effort = vc_flex_.update(time, calibration::value(state_interfaces_[FLEX_VELOCITY]));
    roll_effort = vc_roll_.update(time, calibration::value(state_interfaces_[ROLL_VELOCITY]));
  }

  prev_actuator_l_position_ = actuator_l_position;
  prev_actuator_r_position_ = actuator_r_position;

  (void)command_interfaces_[CMD_FLEX_EFFORT].set_value(flex_effort);
  (void)command_interfaces_[CMD_ROLL_EFFORT].set_value(roll_effort);
  (void)command_interfaces_[CMD_FLEX_CALIBRATED].set_value(calibrated_ ? 1.0 : 0.0);
  (void)command_interfaces_[CMD_ROLL_CALIBRATED].set_value(calibrated_ ? 1.0 : 0.0);
  (void)command_interfaces_[CMD_L_ZERO_OFFSET].set_value(zero_offset_l_);
  (void)command_interfaces_[CMD_R_ZERO_OFFSET].set_value(zero_offset_r_);
  return controller_interface::return_type::OK;
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::WristCalibrationController, controller_interface::ControllerInterface)
