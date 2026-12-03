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
/* ROS 2 port, see pr2_base_controller2.h. update() and the compute* functions are ROS 1's, with
 * the joint states read from the interfaces first and the efforts written to them after.
 */
#include <pr2_mechanism_controllers/pr2_base_controller2.h>

#include <algorithm>
#include <cmath>

#include <angles/angles.h>
#include <pluginlib/class_list_macros.hpp>

namespace controller
{

const static double EPS = 1e-5;

controller_interface::CallbackReturn Pr2BaseController2::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("caster_names", std::vector<std::string>());
    auto_declare<double>("wheel_radius_multiplier", 1.0);
    auto_declare<double>("max_translational_velocity", 0.5);
    auto_declare<double>("max_rotational_velocity", 10.0);
    auto_declare<double>("max_translational_acceleration.x", 0.2);
    auto_declare<double>("max_translational_acceleration.y", 0.2);
    auto_declare<double>("max_rotational_acceleration", 10.0);
    auto_declare<double>("kp_caster_steer", 80.0);
    auto_declare<double>("timeout", 1.0);
    auto_declare<double>("steering_distance_per_radian", 0.0);
    auto_declare<double>("min_steering_turn_rate", 0.0);
    auto_declare<double>("state_publish_rate", 2.0);
    auto_declare<double>("feedforward_trans", 0.0);
    auto_declare<double>("feedforward_rot", 0.0);
    auto_declare<double>("feedforward_trans_ramp", 0.0);
    auto_declare<double>("feedforward_rot_ramp", 0.0);
    auto_declare<std::vector<double>>("caster_velocity_filter.params.a", std::vector<double>());
    auto_declare<std::vector<double>>("caster_velocity_filter.params.b", std::vector<double>());
    auto_declare<std::vector<double>>("wheel_velocity_filter.params.a", std::vector<double>());
    auto_declare<std::vector<double>>("wheel_velocity_filter.params.b", std::vector<double>());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Pr2BaseController2::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  auto logger = node->get_logger();

  caster_names_ = node->get_parameter("caster_names").as_string_array();
  if (caster_names_.empty()) {
    RCLCPP_ERROR(logger, "caster_names is empty");
    return controller_interface::CallbackReturn::ERROR;
  }
  urdf::Model model;
  if (!model.initString(get_robot_description())) {
    RCLCPP_ERROR(logger, "Could not parse the robot description");
    return controller_interface::CallbackReturn::ERROR;
  }
  std::string error;
  if (!base_kinematics_.init(model, caster_names_, node->get_parameter("wheel_radius_multiplier").as_double(), error)) {
    RCLCPP_ERROR(logger, "%s", error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  joint_names_ = base_kinematics_.jointNames();

  max_translational_velocity_ = node->get_parameter("max_translational_velocity").as_double();
  max_rotational_velocity_ = node->get_parameter("max_rotational_velocity").as_double();
  max_accel_ = geometry_msgs::msg::Twist();
  max_accel_.linear.x = node->get_parameter("max_translational_acceleration.x").as_double();
  max_accel_.linear.y = node->get_parameter("max_translational_acceleration.y").as_double();
  max_accel_.angular.z = node->get_parameter("max_rotational_acceleration").as_double();
  kp_caster_steer_ = node->get_parameter("kp_caster_steer").as_double();
  timeout_ = node->get_parameter("timeout").as_double();
  {
    double caster_radius = 0.0;
    for (const auto & caster : base_kinematics_.caster_) {
      caster_radius += std::hypot(caster.offset_.x, caster.offset_.y) / base_kinematics_.num_casters_;
    }
    steering_direction_.configure(caster_radius, node->get_parameter("steering_distance_per_radian").as_double(),
                                  node->get_parameter("min_steering_turn_rate").as_double());
  }
  state_publish_rate_ = node->get_parameter("state_publish_rate").as_double();
  feedforward_.configure(node->get_parameter("feedforward_trans").as_double(),
                         node->get_parameter("feedforward_rot").as_double(),
                         node->get_parameter("feedforward_trans_ramp").as_double(),
                         node->get_parameter("feedforward_rot_ramp").as_double(), max_translational_velocity_,
                         max_rotational_velocity_);
  if (state_publish_rate_ <= 0.0) {
    publish_state_ = false;
    state_publish_time_ = 0.0;
  } else {
    publish_state_ = true;
    state_publish_time_ = 1.0 / state_publish_rate_;
  }

  // Gains as in ROS 1: <caster joint>.position_controller.{p,i,d,...} and <wheel joint>.{p,i,d,...}.
  caster_position_pid_.assign(base_kinematics_.num_casters_, Ros1Pid());
  for (int i = 0; i < base_kinematics_.num_casters_; i++) {
    const std::string & name = base_kinematics_.caster_[i].joint_name_;
    if (!caster_position_pid_[i].init(node, name + ".position_controller")) {
      RCLCPP_ERROR(logger, "Could not initialize position pid controller for %s (no %s.position_controller.p)",
                   name.c_str(), name.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  wheel_pid_controllers_.assign(base_kinematics_.num_wheels_, Ros1Pid());
  for (int j = 0; j < base_kinematics_.num_wheels_; j++) {
    const std::string & name = base_kinematics_.wheel_[j].joint_name_;
    if (!wheel_pid_controllers_[j].init(node, name)) {
      RCLCPP_ERROR(logger, "Could not initialize pid for %s (no %s.p)", name.c_str(), name.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  if (!caster_vel_filter_.configure(node->get_parameter("caster_velocity_filter.params.a").as_double_array(),
                                    node->get_parameter("caster_velocity_filter.params.b").as_double_array(),
                                    base_kinematics_.num_casters_, error)) {
    RCLCPP_ERROR(logger, "BaseController: could not configure velocity filters for casters: %s", error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!wheel_vel_filter_.configure(node->get_parameter("wheel_velocity_filter.params.a").as_double_array(),
                                   node->get_parameter("wheel_velocity_filter.params.b").as_double_array(),
                                   base_kinematics_.num_wheels_, error)) {
    RCLCPP_ERROR(logger, "BaseController: could not configure velocity filters for wheels: %s", error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  filtered_velocity_.assign(base_kinematics_.num_casters_, 0.0);
  filtered_wheel_velocity_.assign(base_kinematics_.num_wheels_, 0.0);

  // ROS 1: "command" in the controller's namespace, i.e. /base_controller/command.
  cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
    "~/command", rclcpp::QoS(1),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) { setCommand(*msg); });

  state_pub_ = node->create_publisher<pr2_mechanism_controllers::msg::BaseControllerState2>("~/state", 1);
  state_publisher_ = std::make_unique<StatePublisher>(state_pub_);
  {
    auto & m = state_publisher_->msg_;
    size_t n = joint_names_.size();
    m.joint_names = joint_names_;
    m.joint_velocity_commanded.assign(n, 0.0);
    m.joint_velocity_measured.assign(n, 0.0);
    m.joint_effort_measured.assign(n, 0.0);
    m.joint_command.assign(n, 0.0);
    m.joint_effort_commanded.assign(n, 0.0);
    m.joint_error.assign(n, 0.0);
    m.joint_effort_error.assign(n, 0.0);
  }

  RCLCPP_INFO(logger, "%d casters, %d wheels; max %.2f m/s, %.2f rad/s; timeout %.2f s",
              base_kinematics_.num_casters_, base_kinematics_.num_wheels_, max_translational_velocity_,
              max_rotational_velocity_, timeout_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration Pr2BaseController2::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : joint_names_) {
    config.names.push_back(name + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration Pr2BaseController2::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : joint_names_) {
    config.names.push_back(name + "/position");
    config.names.push_back(name + "/velocity");
    config.names.push_back(name + "/effort");
  }
  // ROS 1 refused to start with uncalibrated casters; the hardware exports the flag.
  for (const auto & caster : base_kinematics_.caster_) {
    config.names.push_back(caster.joint_name_ + "/calibrated");
  }
  return config;
}

void Pr2BaseController2::setCommand(const geometry_msgs::msg::Twist & cmd_vel)
{
  double vel_mag = sqrt(cmd_vel.linear.x * cmd_vel.linear.x + cmd_vel.linear.y * cmd_vel.linear.y);
  if (vel_mag > EPS) {
    double clamped_vel_mag = std::min(vel_mag, max_translational_velocity_);
    cmd_vel_t_.linear.x = cmd_vel.linear.x * clamped_vel_mag / vel_mag;
    cmd_vel_t_.linear.y = cmd_vel.linear.y * clamped_vel_mag / vel_mag;
  } else {
    cmd_vel_t_.linear.x = 0.0;
    cmd_vel_t_.linear.y = 0.0;
  }
  if (fabs(cmd_vel.angular.z) > EPS) {
    cmd_vel_t_.angular.z = std::clamp(cmd_vel.angular.z, -max_rotational_velocity_, max_rotational_velocity_);
  } else {
    cmd_vel_t_.angular.z = 0.0;
  }

  Command c;
  c.twist = cmd_vel_t_;
  c.seq = ++cmd_seq_written_;
  command_buffer_.writeFromNonRT(c);
}

geometry_msgs::msg::Twist Pr2BaseController2::interpolateCommand(const geometry_msgs::msg::Twist & start,
                                                                 const geometry_msgs::msg::Twist & end,
                                                                 const geometry_msgs::msg::Twist & max_rate,
                                                                 const double & dT)
{
  geometry_msgs::msg::Twist result;
  geometry_msgs::msg::Twist alpha;
  double delta(0), max_delta(0);

  delta = end.linear.x - start.linear.x;
  max_delta = max_rate.linear.x * dT;
  if (fabs(delta) <= max_delta || max_delta < EPS)
    alpha.linear.x = 1;
  else
    alpha.linear.x = max_delta / fabs(delta);

  delta = end.linear.y - start.linear.y;
  max_delta = max_rate.linear.y * dT;
  if (fabs(delta) <= max_delta || max_delta < EPS)
    alpha.linear.y = 1;
  else
    alpha.linear.y = max_delta / fabs(delta);

  delta = end.angular.z - start.angular.z;
  max_delta = max_rate.angular.z * dT;
  if (fabs(delta) <= max_delta || max_delta < EPS)
    alpha.angular.z = 1;
  else
    alpha.angular.z = max_delta / fabs(delta);

  double alpha_min = alpha.linear.x;
  if (alpha.linear.y < alpha_min)
    alpha_min = alpha.linear.y;
  if (alpha.angular.z < alpha_min)
    alpha_min = alpha.angular.z;

  result.linear.x = start.linear.x + alpha_min * (end.linear.x - start.linear.x);
  result.linear.y = start.linear.y + alpha_min * (end.linear.y - start.linear.y);
  result.angular.z = start.angular.z + alpha_min * (end.angular.z - start.angular.z);
  return result;
}

controller_interface::CallbackReturn Pr2BaseController2::on_activate(const rclcpp_lifecycle::State &)
{
  const size_t calibrated_offset = 3 * base_kinematics_.joints_.size();
  for (int i = 0; i < base_kinematics_.num_casters_; i++) {
    // A missing value (NaN) counts as not calibrated.
    if (!(state_interfaces_[calibrated_offset + i].get_optional().value_or(0.0) >= 0.5)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Caster %s is not calibrated. The base controller can only start with calibrated casters.",
                   base_kinematics_.caster_[i].joint_name_.c_str());
      // FAILURE, not ERROR: the controller stays inactive and can be activated once calibrated.
      return controller_interface::CallbackReturn::FAILURE;
    }
  }
  // ROS 1 starting(): times, caster controllers. Additionally the command starts at zero and
  // only a command received after activation is used.
  cmd_vel_ = geometry_msgs::msg::Twist();
  desired_vel_ = geometry_msgs::msg::Twist();
  cmd_valid_ = false;
  auto latest = command_buffer_.readFromNonRT();
  cmd_seq_read_ = latest ? latest->seq : 0;
  for (auto & c : base_kinematics_.caster_) {
    c.steer_angle_stored_ = 0.0;
  }
  readJoints();
  // Keep the casters where they are instead of turning them to 0 at the first zero command.
  for (auto & c : base_kinematics_.caster_) {
    c.steer_angle_stored_ = c.joint_->position_;
  }
  // Steer for the translation the casters point along on average, as lines (doubled angles).
  {
    double sin_sum = 0.0, cos_sum = 0.0;
    for (const auto & c : base_kinematics_.caster_) {
      sin_sum += std::sin(2.0 * c.joint_->position_);
      cos_sum += std::cos(2.0 * c.joint_->position_);
    }
    steering_direction_.reset(0.5 * std::atan2(sin_sum, cos_sum));
  }
  // As ROS 1 starting(): PID integrals, filter histories and the state publishing time carry over
  // (the filters and PIDs start fresh only when configured; the first state message goes out on
  // the first update).
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Pr2BaseController2::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & ci : command_interfaces_) {
    (void)ci.set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

void Pr2BaseController2::readJoints()
{
  for (size_t k = 0; k < base_kinematics_.joints_.size(); ++k) {
    JointData & j = base_kinematics_.joints_[k];
    j.position_ = state_interfaces_[3 * k].get_optional().value_or(j.position_);
    j.velocity_ = state_interfaces_[3 * k + 1].get_optional().value_or(j.velocity_);
    j.measured_effort_ = state_interfaces_[3 * k + 2].get_optional().value_or(j.measured_effort_);
  }
}

void Pr2BaseController2::writeJoints()
{
  for (size_t k = 0; k < base_kinematics_.joints_.size(); ++k) {
    (void)command_interfaces_[k].set_value(base_kinematics_.joints_[k].commanded_effort_);
  }
}

controller_interface::return_type Pr2BaseController2::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  readJoints();
  double dT = std::min<double>(std::max(0.0, period.seconds()), base_kinematics_.MAX_DT_);

  Command * cmd = command_buffer_.readFromRT();
  if (cmd && cmd->seq != cmd_seq_read_) {
    desired_vel_ = cmd->twist;
    cmd_seq_read_ = cmd->seq;
    cmd_received_timestamp_ = time;
    cmd_valid_ = true;
  }

  if (!cmd_valid_ || (time - cmd_received_timestamp_).seconds() > timeout_) {
    cmd_vel_.linear.x = 0;
    cmd_vel_.linear.y = 0;
    cmd_vel_.angular.z = 0;
  } else {
    cmd_vel_ = interpolateCommand(cmd_vel_, desired_vel_, max_accel_, dT);
  }

  computeJointCommands(dT);
  writeJoints();

  if (publish_state_)
    publishState(time);
  return controller_interface::return_type::OK;
}

void Pr2BaseController2::publishState(const rclcpp::Time & time)
{
  if ((time - last_publish_time_).seconds() < state_publish_time_) {
    return;
  }
  if (state_publisher_->trylock()) {
    auto & m = state_publisher_->msg_;
    m.command.linear.x = cmd_vel_.linear.x;
    m.command.linear.y = cmd_vel_.linear.y;
    m.command.angular.z = cmd_vel_.angular.z;
    const int nc = base_kinematics_.num_casters_;
    for (int i = 0; i < nc; i++) {
      const Caster & c = base_kinematics_.caster_[i];
      m.joint_names[i] = c.joint_name_;
      m.joint_velocity_measured[i] = c.joint_->velocity_;
      m.joint_command[i] = c.steer_angle_desired_;
      m.joint_error[i] = c.joint_->position_ - c.steer_angle_desired_;
      m.joint_effort_measured[i] = c.joint_->measured_effort_;
      m.joint_effort_commanded[i] = c.joint_->commanded_effort_;
      m.joint_effort_error[i] = c.joint_->measured_effort_ - c.joint_->commanded_effort_;
    }
    for (int i = 0; i < base_kinematics_.num_wheels_; i++) {
      const Wheel & w = base_kinematics_.wheel_[i];
      // Field use as in ROS 1 (joint_command and joint_error of the wheels as there).
      m.joint_names[i + nc] = w.joint_name_;
      m.joint_velocity_commanded[i + nc] = w.wheel_speed_cmd_;
      m.joint_velocity_measured[i + nc] = w.joint_->velocity_;
      m.joint_command[i + nc] = w.joint_->velocity_ - w.wheel_speed_cmd_;
      m.joint_error[i + nc] = w.wheel_speed_cmd_;
      m.joint_effort_measured[i + nc] = w.joint_->measured_effort_;
      m.joint_effort_commanded[i + nc] = w.joint_->commanded_effort_;
      m.joint_effort_error[i + nc] = w.joint_->measured_effort_ - w.joint_->commanded_effort_;
    }
    state_publisher_->unlockAndPublish();
    last_publish_time_ = time;
  }
}

void Pr2BaseController2::computeJointCommands(const double & dT)
{
  base_kinematics_.computeWheelPositions();
  computeDesiredCasterSteer(dT);
  computeDesiredWheelSpeeds(dT);
}

void Pr2BaseController2::computeDesiredCasterSteer(const double & dT)
{
  geometry_msgs::msg::Twist result;

  double steer_angle_desired(0.0), steer_angle_desired_m_pi(0.0);
  double error_steer(0.0), error_steer_m_pi(0.0);
  double trans_vel = sqrt(cmd_vel_.linear.x * cmd_vel_.linear.x + cmd_vel_.linear.y * cmd_vel_.linear.y);

  for (int i = 0; i < base_kinematics_.num_casters_; i++) {
    filtered_velocity_[i] = 0.0 - base_kinematics_.caster_[i].joint_->velocity_;
  }
  caster_vel_filter_.update(filtered_velocity_, filtered_velocity_);

  const bool commanded = trans_vel >= EPS || fabs(cmd_vel_.angular.z) >= EPS;
  if (commanded) {
    steering_direction_.update(cmd_vel_, dT);
  }
  const geometry_msgs::msg::Twist steering_twist = steering_direction_.twist();

  for (int i = 0; i < base_kinematics_.num_casters_; i++) {
    result = base_kinematics_.pointVel2D(base_kinematics_.caster_[i].offset_, steering_twist);
    if (!commanded) {
      steer_angle_desired = base_kinematics_.caster_[i].steer_angle_stored_;
    } else {
      steer_angle_desired = atan2(result.linear.y, result.linear.x);
      base_kinematics_.caster_[i].steer_angle_stored_ = steer_angle_desired;
    }
    steer_angle_desired_m_pi = angles::normalize_angle(steer_angle_desired + M_PI);
    error_steer = angles::shortest_angular_distance(base_kinematics_.caster_[i].joint_->position_, steer_angle_desired);
    error_steer_m_pi =
      angles::shortest_angular_distance(base_kinematics_.caster_[i].joint_->position_, steer_angle_desired_m_pi);

    if (fabs(error_steer_m_pi) < fabs(error_steer)) {
      error_steer = error_steer_m_pi;
      steer_angle_desired = steer_angle_desired_m_pi;
    }
    base_kinematics_.caster_[i].steer_angle_desired_ = steer_angle_desired;
    double command = caster_position_pid_[i].computeCommand(error_steer, filtered_velocity_[i], dT);
    base_kinematics_.caster_[i].joint_->commanded_effort_ = command;
    base_kinematics_.caster_[i].caster_position_error_ = error_steer;
  }
}

void Pr2BaseController2::computeDesiredWheelSpeeds(const double & dT)
{
  geometry_msgs::msg::Twist wheel_point_velocity;
  geometry_msgs::msg::Twist wheel_point_velocity_projected;
  geometry_msgs::msg::Twist wheel_caster_steer_component;
  geometry_msgs::msg::Twist caster_2d_velocity;

  caster_2d_velocity.linear.x = 0;
  caster_2d_velocity.linear.y = 0;
  caster_2d_velocity.angular.z = 0;

  for (int i = 0; i < base_kinematics_.num_wheels_; i++) {
    filtered_wheel_velocity_[i] = base_kinematics_.wheel_[i].joint_->velocity_;
  }
  wheel_vel_filter_.update(filtered_wheel_velocity_, filtered_wheel_velocity_);

  const geometry_msgs::msg::Twist wheel_command = feedforward_.apply(cmd_vel_);
  double steer_angle_actual = 0;
  for (int i = 0; i < base_kinematics_.num_wheels_; i++) {
    base_kinematics_.wheel_[i].updatePosition();
    caster_2d_velocity.angular.z = 0.0 - base_kinematics_.wheel_[i].parent_->caster_position_error_;
    steer_angle_actual = base_kinematics_.wheel_[i].parent_->joint_->position_;
    wheel_point_velocity = base_kinematics_.pointVel2D(base_kinematics_.wheel_[i].position_, wheel_command);
    wheel_caster_steer_component =
      base_kinematics_.pointVel2D(base_kinematics_.wheel_[i].offset_, caster_2d_velocity);

    double costh = cos(-steer_angle_actual);
    double sinth = sin(-steer_angle_actual);

    wheel_point_velocity_projected.linear.x = costh * wheel_point_velocity.linear.x - sinth * wheel_point_velocity.linear.y;
    wheel_point_velocity_projected.linear.y = sinth * wheel_point_velocity.linear.x + costh * wheel_point_velocity.linear.y;
    base_kinematics_.wheel_[i].wheel_speed_cmd_ =
      (wheel_point_velocity_projected.linear.x) / (base_kinematics_.wheel_[i].wheel_radius_);
    double steer_vel = -wheel_caster_steer_component.linear.x / base_kinematics_.wheel_[i].wheel_radius_;
    double forward_vel = base_kinematics_.wheel_[i].wheel_speed_cmd_ - filtered_wheel_velocity_[i];
    double command = wheel_pid_controllers_[i].computeCommand(steer_vel, forward_vel, dT);
    base_kinematics_.wheel_[i].joint_->commanded_effort_ = command;
  }
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::Pr2BaseController2, controller_interface::ControllerInterface)
