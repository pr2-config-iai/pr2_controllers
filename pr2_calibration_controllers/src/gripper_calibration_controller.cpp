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

/* ROS 2 port, see gripper_calibration_controller.h. update() is ROS 1's. */
#include "pr2_calibration_controllers/gripper_calibration_controller.h"

#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace controller
{

namespace
{
constexpr size_t CMD_EFFORT = 0, CMD_CALIBRATED = 1, CMD_ZERO_OFFSET = 2;
constexpr size_t VELOCITY = 0, ACTUATOR_POSITION = 1;
}  // namespace

controller_interface::CallbackReturn GripperCalibrationController::on_init()
{
  try {
    auto_declare<std::string>("joint", "");
    auto_declare<std::string>("actuator", "");
    auto_declare<std::vector<std::string>>("other_joints", {});
    auto_declare<double>("stopped_velocity_tolerance", 0.0001);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GripperCalibrationController::on_configure(const rclcpp_lifecycle::State &)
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

  stopped_velocity_tolerance_ = node->get_parameter("stopped_velocity_tolerance").as_double();
  other_joints_ = node->get_parameter("other_joints").as_string_array();
  for (const auto & name : other_joints_) {
    if (!model.getJoint(name)) {
      RCLCPP_ERROR(logger, "Could not find joint \"%s\" (namespace: %s)", name.c_str(), ns);
      return controller_interface::CallbackReturn::ERROR;
    }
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

  joint_name_ = node->get_parameter("joint").as_string();
  if (joint_name_.empty()) {
    RCLCPP_ERROR(logger, "No joint given (namespace: %s)", ns);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!model.getJoint(joint_name_)) {
    RCLCPP_ERROR(logger, "Could not find joint \"%s\" (namespace: %s)", joint_name_.c_str(), ns);
    return controller_interface::CallbackReturn::ERROR;
  }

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

controller_interface::InterfaceConfiguration GripperCalibrationController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/effort", joint_name_ + "/calibrated", actuator_name_ + "/zero_offset"}};
}

controller_interface::InterfaceConfiguration GripperCalibrationController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/velocity", actuator_name_ + "/actuator_position"}};
}

controller_interface::CallbackReturn GripperCalibrationController::on_activate(const rclcpp_lifecycle::State &)
{
  // ROS 1 starting()
  state_ = INITIALIZED;
  zero_offset_ = 0.0;
  calibrated_ = false;
  (void)command_interfaces_[CMD_EFFORT].set_value(0.0);
  (void)command_interfaces_[CMD_CALIBRATED].set_value(0.0);
  (void)command_interfaces_[CMD_ZERO_OFFSET].set_value(zero_offset_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GripperCalibrationController::on_deactivate(const rclcpp_lifecycle::State &)
{
  (void)command_interfaces_[CMD_EFFORT].set_value(0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type GripperCalibrationController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  const double velocity = calibration::value(state_interfaces_[VELOCITY]);
  double effort = 0.0;
  bool update_vc = true;

  switch (state_) {
    case INITIALIZED:
      state_ = BEGINNING;
      update_vc = false;  // ROS 1 returned here, before the velocity controller's update
      break;
    case BEGINNING:
      count_ = 0;
      stop_count_ = 0;
      calibrated_ = false;
      zero_offset_ = 0.0;
      vc_.setCommand(search_velocity_);
      state_ = STARTING;
      break;
    case STARTING:
      // Makes sure we start moving for a bit before checking if we've stopped.
      if (++count_ > 100) {
        count_ = 0;
        stop_count_ = 0;
        state_ = CLOSING;
      }
      break;
    case CLOSING:
      // Makes sure the gripper is stopped for a while before cal
      if (std::fabs(velocity) < this->stopped_velocity_tolerance_)
        stop_count_++;
      else
        stop_count_ = 0;

      if (stop_count_ > 100) {
        state_ = BACK_OFF;
        stop_count_ = 0;
        vc_.setCommand(-1 * search_velocity_);
      }
      break;
    case BACK_OFF:  // Back off so we can reset from a known good position
      if (++stop_count_ > 1000) {
        state_ = CLOSING_SLOWLY;
        count_ = 0;
        stop_count_ = 0;
        vc_.setCommand(1.0 * search_velocity_);
      }
      break;
    case CLOSING_SLOWLY:  // Close slowly to avoid windup
      // Makes sure the gripper is stopped for a while before cal
      if (std::fabs(velocity) < this->stopped_velocity_tolerance_)
        stop_count_++;
      else
        stop_count_ = 0;

      if (stop_count_ > 500) {
        state_ = CALIBRATED;
        zero_offset_ = calibration::value(state_interfaces_[ACTUATOR_POSITION]);
        calibrated_ = true;  // and the other joints: the hardware sets the whole transmission
        vc_.setCommand(0);
      }
      break;
    case CALIBRATED:
      pub_calibrated_.publish(time);
      break;
  }

  if (update_vc && state_ != CALIBRATED) {
    effort = vc_.update(time, velocity);
  }

  (void)command_interfaces_[CMD_EFFORT].set_value(effort);
  (void)command_interfaces_[CMD_CALIBRATED].set_value(calibrated_ ? 1.0 : 0.0);
  (void)command_interfaces_[CMD_ZERO_OFFSET].set_value(zero_offset_);
  return controller_interface::return_type::OK;
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::GripperCalibrationController, controller_interface::ControllerInterface)
