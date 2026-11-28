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

/* ROS 2 port, see joint_calibration_controller.h. update() is ROS 1's. */
#include "pr2_calibration_controllers/joint_calibration_controller.h"

#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace controller
{

namespace
{
// Interface order (command_ and state_interface_configuration).
constexpr size_t CMD_EFFORT = 0, CMD_CALIBRATED = 1, CMD_ZERO_OFFSET = 2;
constexpr size_t POSITION = 0, VELOCITY = 1, CALIBRATION_READING = 2, RISING_EDGE = 3;
}  // namespace

controller_interface::CallbackReturn JointCalibrationController::on_init()
{
  try {
    auto_declare<std::string>("joint", "");
    auto_declare<std::string>("actuator", "");
    auto_declare<std::string>("transmission", "");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointCalibrationController::on_configure(const rclcpp_lifecycle::State &)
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

  // Joint
  joint_name_ = node->get_parameter("joint").as_string();
  if (joint_name_.empty()) {
    RCLCPP_ERROR(logger, "No joint given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  auto joint = model.getJoint(joint_name_);
  if (!joint) {
    RCLCPP_ERROR(logger, "Could not find joint %s (namespace: %s)", joint_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!joint->calibration) {
    RCLCPP_ERROR(logger, "Joint %s has no calibration reference position specified (namespace: %s)",
                 joint_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  // Actuator
  actuator_name_ = node->get_parameter("actuator").as_string();
  if (actuator_name_.empty()) {
    RCLCPP_ERROR(logger, "No actuator given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!calibration::hasActuator(description, actuator_name_)) {
    RCLCPP_ERROR(logger, "Could not find actuator %s (namespace: %s)", actuator_name_.c_str(), ns);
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
    RCLCPP_ERROR(logger, "Could not find transmission %s (namespace: %s)", transmission_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!node->has_parameter("velocity")) {
    node->declare_parameter("velocity", rclcpp::ParameterValue(), rcl_interfaces::msg::ParameterDescriptor().set__dynamic_typing(true));
  }
  rclcpp::Parameter velocity;
  if (!node->get_parameter("velocity", velocity) || velocity.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    RCLCPP_ERROR(logger, "Velocity value was not specified (namespace: %s)", ns);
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
    RCLCPP_ERROR(logger, "Negative search velocity is not supported for joint %s. Making the search velocity positive.", joint_name_.c_str());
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

  // Contained velocity controller
  if (!vc_.init(node, "pid")) {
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

controller_interface::InterfaceConfiguration JointCalibrationController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/effort", joint_name_ + "/calibrated", actuator_name_ + "/zero_offset"}};
}

controller_interface::InterfaceConfiguration JointCalibrationController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/position", joint_name_ + "/velocity", actuator_name_ + "/calibration_reading",
           actuator_name_ + "/calibration_rising_edge"}};
}

controller_interface::CallbackReturn JointCalibrationController::on_activate(const rclcpp_lifecycle::State &)
{
  // ROS 1 starting()
  state_ = INITIALIZED;
  calibrated_ = false;
  zero_offset_ = 0.0;
  (void)command_interfaces_[CMD_EFFORT].set_value(0.0);
  (void)command_interfaces_[CMD_CALIBRATED].set_value(0.0);
  (void)command_interfaces_[CMD_ZERO_OFFSET].set_value(zero_offset_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointCalibrationController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // The flag and the offset stay as they are (the hardware only applies them while claimed).
  (void)command_interfaces_[CMD_EFFORT].set_value(0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type JointCalibrationController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  const double position = calibration::value(state_interfaces_[POSITION]);
  const double velocity = calibration::value(state_interfaces_[VELOCITY]);
  const int calibration_reading = static_cast<int>(calibration::value(state_interfaces_[CALIBRATION_READING]));
  double effort = 0.0;

  switch (state_) {
    case INITIALIZED:
      vc_.setCommand(0.0);
      state_ = BEGINNING;
      break;
    case BEGINNING:
      if (calibration_reading & 1) {
        state_ = MOVING_TO_LOW;
      } else {
        state_ = MOVING_TO_HIGH;
        original_position_ = position;
      }
      break;
    case MOVING_TO_LOW:
      vc_.setCommand(-search_velocity_);
      if (!(calibration_reading & 1)) {
        if (--countdown_ <= 0) {
          state_ = MOVING_TO_HIGH;
          original_position_ = position;
        }
      } else {
        countdown_ = 200;
      }
      break;
    case MOVING_TO_HIGH: {
      vc_.setCommand(search_velocity_);
      if (calibration_reading & 1) {
        // detect when we hit the wrong transition because someone pushed the joint during calibration
        if ((search_velocity_ > 0.0 && (position - original_position_) < 0) ||
            (search_velocity_ < 0.0 && (position - original_position_) > 0)) {
          RCLCPP_ERROR(get_node()->get_logger(), "Joint hit the falling edge instead of the rising edge. Calibrating again...");
          // ROS 1: state_ = BEGINNING after ros::Duration(1.0).sleep() in the realtime loop.
          state_ = WAITING;
          wait_until_ns_ = time.nanoseconds() + 1000000000LL;  // give joint some time to move away from transition
          break;
        }

        // store position of flag in actuator
        zero_offset_ = calibration::value(state_interfaces_[RISING_EDGE]);
        // mark the joint as calibrated
        calibrated_ = true;
        state_ = CALIBRATED;
        vc_.setCommand(0.0);
      }
      break;
    }
    case CALIBRATED:
      pub_calibrated_.publish(time);
      break;
    case WAITING:
      if (time.nanoseconds() >= wait_until_ns_) {
        state_ = BEGINNING;
      }
      break;
  }

  if (state_ != CALIBRATED && state_ != WAITING) {
    effort = vc_.update(time, velocity);
  }

  (void)command_interfaces_[CMD_EFFORT].set_value(effort);
  (void)command_interfaces_[CMD_CALIBRATED].set_value(calibrated_ ? 1.0 : 0.0);
  (void)command_interfaces_[CMD_ZERO_OFFSET].set_value(zero_offset_);
  return controller_interface::return_type::OK;
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::JointCalibrationController, controller_interface::ControllerInterface)
