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

/* ROS 2 port, see caster_calibration_controller.h. update() is ROS 1's. */
#include "pr2_calibration_controllers/caster_calibration_controller.h"

#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace controller
{

// pr2_mechanism_controllers/src/caster_controller.cpp
const double CasterController::WHEEL_RADIUS = 0.079;
const double CasterController::WHEEL_OFFSET = 0.049;

bool CasterController::init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  return caster_vel_.init(node, "caster_pid") && wheel_l_vel_.init(node, "wheel_pid") && wheel_r_vel_.init(node, "wheel_pid");
}

void CasterController::update(const rclcpp::Time & time, double caster_velocity, double wheel_l_velocity,
                              double wheel_r_velocity, double & caster_effort, double & wheel_l_effort,
                              double & wheel_r_effort)
{
  caster_vel_.setCommand(steer_velocity_);

  double wd = drive_velocity_ / WHEEL_RADIUS;  // Angular velocity due to driving
  double ws = (WHEEL_OFFSET / WHEEL_RADIUS) * steer_velocity_;  // Angular velocity due to steering
  wheel_r_vel_.setCommand(wd + ws);
  wheel_l_vel_.setCommand(wd - ws);

  caster_effort = caster_vel_.update(time, caster_velocity);
  wheel_l_effort = wheel_l_vel_.update(time, wheel_l_velocity);
  wheel_r_effort = wheel_r_vel_.update(time, wheel_r_velocity);
}

namespace
{
constexpr size_t CMD_CASTER_EFFORT = 0, CMD_WHEEL_L_EFFORT = 1, CMD_WHEEL_R_EFFORT = 2, CMD_CASTER_CALIBRATED = 3,
                 CMD_WHEEL_L_CALIBRATED = 4, CMD_WHEEL_R_CALIBRATED = 5, CMD_ZERO_OFFSET = 6;
constexpr size_t POSITION = 0, VELOCITY = 1, WHEEL_L_VELOCITY = 2, WHEEL_R_VELOCITY = 3, CALIBRATION_READING = 4,
                 RISING_EDGE = 5, FALLING_EDGE = 6;
}  // namespace

controller_interface::CallbackReturn CasterCalibrationController::on_init()
{
  try {
    for (const char * name : {"joints.caster", "joints.wheel_l", "joints.wheel_r", "actuator", "transmission"}) {
      auto_declare<std::string>(name, "");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CasterCalibrationController::on_configure(const rclcpp_lifecycle::State &)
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

  // Joints
  joint_name_ = node->get_parameter("joints.caster").as_string();
  if (joint_name_.empty()) {
    RCLCPP_ERROR(logger, "No joint given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  auto joint = model.getJoint(joint_name_);
  if (!joint) {
    RCLCPP_ERROR(logger, "Could not find joint \"%s\" (namespace: %s)", joint_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!joint->calibration) {
    RCLCPP_ERROR(logger, "Joint \"%s\" has no calibration reference position specified (namespace: %s)",
                 joint_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!node->has_parameter("velocity")) {
    node->declare_parameter("velocity", rclcpp::ParameterValue(),
                            rcl_interfaces::msg::ParameterDescriptor().set__dynamic_typing(true));
  }
  rclcpp::Parameter velocity;
  if (!node->get_parameter("velocity", velocity) || velocity.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    RCLCPP_ERROR(logger, "No velocity given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  search_velocity_ = velocity.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? velocity.as_int() : velocity.as_double();

  // check if calibration fields are supported by this controller
  if (!joint->calibration->falling && !joint->calibration->rising) {
    RCLCPP_ERROR(logger, "No rising or falling edge is specified for calibration of joint %s. Note that the reference_position is not used any more", joint_name_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (joint->calibration->falling && joint->calibration->rising && joint->type != urdf::Joint::CONTINUOUS) {
    RCLCPP_ERROR(logger, "Both rising and falling edge are specified for non-continuous joint %s. This is not supported.", joint_name_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (search_velocity_ < 0) {
    search_velocity_ *= -1;
    RCLCPP_WARN(logger, "Negative search velocity is not supported for joint %s. Making the search velocity positve.", joint_name_.c_str());
  }

  // finds search velocity based on rising or falling edge
  if (joint->calibration->falling && joint->calibration->rising) {
    RCLCPP_DEBUG(logger, "Using positive search velocity for joint %s", joint_name_.c_str());
  } else if (joint->calibration->falling) {
    search_velocity_ *= -1.0;
    RCLCPP_DEBUG(logger, "Using negative search velocity for joint %s", joint_name_.c_str());
  } else if (joint->calibration->rising) {
    RCLCPP_DEBUG(logger, "Using positive search velocity for joint %s", joint_name_.c_str());
  }

  for (auto [param, name] : {std::pair<const char *, std::string *>{"joints.wheel_l", &wheel_l_joint_name_},
                             std::pair<const char *, std::string *>{"joints.wheel_r", &wheel_r_joint_name_}}) {
    *name = node->get_parameter(param).as_string();
    if (name->empty()) {
      RCLCPP_ERROR(logger, "No joint given (namespace: %s)", ns);
      return controller_interface::CallbackReturn::ERROR;
    }
    if (!model.getJoint(*name)) {
      RCLCPP_ERROR(logger, "Could not find joint \"%s\" (namespace: %s)", name->c_str(), ns);
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // Actuator
  actuator_name_ = node->get_parameter("actuator").as_string();
  if (actuator_name_.empty()) {
    RCLCPP_ERROR(logger, "No actuator given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!calibration::hasActuator(description, actuator_name_)) {
    RCLCPP_ERROR(logger, "Could not find actuator \"%s\" (namespace: %s)", actuator_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  state_ = INITIALIZED;
  calibrated_ = false;

  // Transmission
  transmission_name_ = node->get_parameter("transmission").as_string();
  if (transmission_name_.empty()) {
    RCLCPP_ERROR(logger, "No transmission given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!calibration::hasTransmission(description, transmission_name_)) {
    RCLCPP_ERROR(logger, "Could not find transmission \"%s\" (namespace: %s)", transmission_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!cc_.init(node)) {
    RCLCPP_ERROR(logger, "No p gain specified for caster_pid or wheel_pid (namespace: %s)", ns);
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

controller_interface::InterfaceConfiguration CasterCalibrationController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/effort", wheel_l_joint_name_ + "/effort", wheel_r_joint_name_ + "/effort",
           joint_name_ + "/calibrated", wheel_l_joint_name_ + "/calibrated", wheel_r_joint_name_ + "/calibrated",
           actuator_name_ + "/zero_offset"}};
}

controller_interface::InterfaceConfiguration CasterCalibrationController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/position", joint_name_ + "/velocity", wheel_l_joint_name_ + "/velocity",
           wheel_r_joint_name_ + "/velocity", actuator_name_ + "/calibration_reading",
           actuator_name_ + "/calibration_rising_edge", actuator_name_ + "/calibration_falling_edge"}};
}

controller_interface::CallbackReturn CasterCalibrationController::on_activate(const rclcpp_lifecycle::State &)
{
  // ROS 1 starting()
  state_ = INITIALIZED;
  zero_offset_ = 0.0;
  calibrated_ = false;
  for (size_t i = CMD_CASTER_EFFORT; i <= CMD_WHEEL_R_CALIBRATED; ++i) {
    (void)command_interfaces_[i].set_value(0.0);
  }
  (void)command_interfaces_[CMD_ZERO_OFFSET].set_value(zero_offset_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CasterCalibrationController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (size_t i : {CMD_CASTER_EFFORT, CMD_WHEEL_L_EFFORT, CMD_WHEEL_R_EFFORT}) {
    (void)command_interfaces_[i].set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type CasterCalibrationController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  const double position = calibration::value(state_interfaces_[POSITION]);
  const bool calibration_reading = static_cast<int>(calibration::value(state_interfaces_[CALIBRATION_READING])) & 1;

  switch (state_) {
    case INITIALIZED:
      cc_.steer_velocity_ = 0.0;
      cc_.drive_velocity_ = 0.0;
      state_ = BEGINNING;
      break;
    case BEGINNING:
      beginning_ns_ = time.nanoseconds();
      original_switch_state_ = calibration_reading;
      original_position_ = position;
      cc_.steer_velocity_ = (original_switch_state_ ? -search_velocity_ : search_velocity_);
      state_ = MOVING;
      break;
    case MOVING: {
      bool switch_state_ = calibration_reading;
      if (switch_state_ != original_switch_state_) {
        // detect when we hit the wrong transition because someone pushed the caster during calibration
        if ((cc_.steer_velocity_ > 0.0 && (position - original_position_) < 0) ||
            (cc_.steer_velocity_ < 0.0 && (position - original_position_) > 0)) {
          // ROS 1: state_ = BEGINNING after ros::Duration(1.0).sleep() in the realtime loop.
          state_ = WAITING;
          wait_until_ns_ = time.nanoseconds() + 1000000000LL;  // give caster some time to move away from transition
          break;
        }

        // Where was the joint when the optical switch triggered?
        if (switch_state_ == true)
          zero_offset_ = calibration::value(state_interfaces_[RISING_EDGE]);
        else
          zero_offset_ = calibration::value(state_interfaces_[FALLING_EDGE]);

        calibrated_ = true;
        state_ = CALIBRATED;
        cc_.steer_velocity_ = 0.0;
      } else {
        // The caster is not strong enough to consistently move.  The
        // rest of this block contains the hacks to ensure that
        // calibration always completes.

        if (time.nanoseconds() > beginning_ns_ + 6000000000LL) {
          if ((unstick_iter_ / 1000) % 2 == 0)
            cc_.steer_velocity_ = 4.0 * (original_switch_state_ ? -search_velocity_ : search_velocity_);
          else
            cc_.steer_velocity_ = 0.0;
          ++unstick_iter_;
        } else
          unstick_iter_ = 0;
      }
      break;
    }
    case CALIBRATED:
      cc_.steer_velocity_ = 0.0;
      pub_calibrated_.publish(time);
      break;
    case WAITING:
      if (time.nanoseconds() >= wait_until_ns_) {
        state_ = BEGINNING;
      }
      break;
  }

  double caster_effort = 0.0, wheel_l_effort = 0.0, wheel_r_effort = 0.0;
  if (state_ != CALIBRATED && state_ != WAITING) {
    cc_.update(time, calibration::value(state_interfaces_[VELOCITY]), calibration::value(state_interfaces_[WHEEL_L_VELOCITY]),
               calibration::value(state_interfaces_[WHEEL_R_VELOCITY]), caster_effort, wheel_l_effort, wheel_r_effort);
  }

  const double flag = calibrated_ ? 1.0 : 0.0;
  (void)command_interfaces_[CMD_CASTER_EFFORT].set_value(caster_effort);
  (void)command_interfaces_[CMD_WHEEL_L_EFFORT].set_value(wheel_l_effort);
  (void)command_interfaces_[CMD_WHEEL_R_EFFORT].set_value(wheel_r_effort);
  (void)command_interfaces_[CMD_CASTER_CALIBRATED].set_value(flag);
  (void)command_interfaces_[CMD_WHEEL_L_CALIBRATED].set_value(flag);
  (void)command_interfaces_[CMD_WHEEL_R_CALIBRATED].set_value(flag);
  (void)command_interfaces_[CMD_ZERO_OFFSET].set_value(zero_offset_);
  return controller_interface::return_type::OK;
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::CasterCalibrationController, controller_interface::ControllerInterface)
