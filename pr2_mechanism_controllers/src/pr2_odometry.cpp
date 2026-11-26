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
 * Author: Sachin Chitta and Matthew Piccoli
 */
/* ROS 2 port, see pr2_odometry.h. updateOdometry, computeBaseVelocity, getCorrectedWheelSpeed,
 * iterativeLeastSquares, findWeightMatrix and populateCovariance are ROS 1's.
 */
#include "pr2_mechanism_controllers/pr2_odometry.h"

#include <cfloat>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>

namespace controller
{

const static double ODOMETRY_THRESHOLD = 1e-4;
const static double MAX_ALLOWABLE_SVD_TIME = 3e-4;

controller_interface::CallbackReturn Pr2Odometry::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("caster_names", std::vector<std::string>());
    auto_declare<double>("wheel_radius_multiplier", 1.0);
    auto_declare<double>("odometer.initial_distance", 0.0);
    auto_declare<double>("odometer.initial_angle", 0.0);
    auto_declare<double>("odom.initial_x", 0.0);
    auto_declare<double>("odom.initial_y", 0.0);
    auto_declare<double>("odom.initial_yaw", 0.0);
    auto_declare<bool>("publish_tf", true);
    auto_declare<int>("ils_max_iterations", 3);
    auto_declare<std::string>("odom_frame", "odom");
    auto_declare<std::string>("base_footprint_frame", "base_footprint");
    auto_declare<std::string>("base_link_frame", "base_link");
    auto_declare<double>("x_stddev", 0.002);
    auto_declare<double>("y_stddev", 0.002);
    auto_declare<double>("rotation_stddev", 0.017);
    auto_declare<double>("cov_xy", 0.0);
    auto_declare<double>("cov_xrotation", 0.0);
    auto_declare<double>("cov_yrotation", 0.0);
    auto_declare<bool>("verbose", false);
    auto_declare<double>("odom_publish_rate", 30.0);
    auto_declare<double>("odometer_publish_rate", 1.0);
    auto_declare<double>("state_publish_rate", 1.0);
    auto_declare<double>("caster_calibration_multiplier", 1.0);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception while declaring parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Pr2Odometry::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  auto logger = node->get_logger();

  odometer_distance_ = node->get_parameter("odometer.initial_distance").as_double();
  odometer_angle_ = node->get_parameter("odometer.initial_angle").as_double();
  odom_.x = node->get_parameter("odom.initial_x").as_double();
  odom_.y = node->get_parameter("odom.initial_y").as_double();
  odom_.z = node->get_parameter("odom.initial_yaw").as_double();
  publish_tf_ = node->get_parameter("publish_tf").as_bool();
  ils_max_iterations_ = static_cast<int>(node->get_parameter("ils_max_iterations").as_int());
  odom_frame_ = node->get_parameter("odom_frame").as_string();
  base_footprint_frame_ = node->get_parameter("base_footprint_frame").as_string();
  base_link_frame_ = node->get_parameter("base_link_frame").as_string();
  sigma_x_ = node->get_parameter("x_stddev").as_double();
  sigma_y_ = node->get_parameter("y_stddev").as_double();
  sigma_theta_ = node->get_parameter("rotation_stddev").as_double();
  cov_x_y_ = node->get_parameter("cov_xy").as_double();
  cov_x_theta_ = node->get_parameter("cov_xrotation").as_double();
  cov_y_theta_ = node->get_parameter("cov_yrotation").as_double();
  verbose_ = node->get_parameter("verbose").as_bool();
  odom_publish_rate_ = node->get_parameter("odom_publish_rate").as_double();
  odometer_publish_rate_ = node->get_parameter("odometer_publish_rate").as_double();
  state_publish_rate_ = node->get_parameter("state_publish_rate").as_double();
  caster_calibration_multiplier_ = node->get_parameter("caster_calibration_multiplier").as_double();

  if (odom_publish_rate_ <= 0.0) {
    expected_publish_time_ = 0.0;
    publish_odom_ = false;
  } else {
    expected_publish_time_ = 1.0 / odom_publish_rate_;
    publish_odom_ = true;
  }
  if (odometer_publish_rate_ <= 0.0) {
    expected_odometer_publish_time_ = 0.0;
    publish_odometer_ = false;
  } else {
    expected_odometer_publish_time_ = 1.0 / odometer_publish_rate_;
    publish_odometer_ = true;
  }
  if (state_publish_rate_ <= 0.0) {
    expected_state_publish_time_ = 0.0;
    publish_state_ = false;
  } else {
    expected_state_publish_time_ = 1.0 / state_publish_rate_;
    publish_state_ = true;
  }

  std::vector<std::string> caster_names = node->get_parameter("caster_names").as_string_array();
  if (caster_names.empty()) {
    RCLCPP_ERROR(logger, "caster_names is empty");
    return controller_interface::CallbackReturn::ERROR;
  }
  urdf::Model model;
  if (!model.initString(get_robot_description())) {
    RCLCPP_ERROR(logger, "Could not parse the robot description");
    return controller_interface::CallbackReturn::ERROR;
  }
  std::string error;
  if (!base_kin_.init(model, caster_names, node->get_parameter("wheel_radius_multiplier").as_double(), error)) {
    RCLCPP_ERROR(logger, "%s", error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (2 * base_kin_.num_wheels_ != OdomMatrix16x1::RowsAtCompileTime) {
    RCLCPP_ERROR(logger, "The odometry needs 8 wheels, the URDF gives %d", base_kin_.num_wheels_);
    return controller_interface::CallbackReturn::ERROR;
  }
  joint_names_ = base_kin_.jointNames();

  cbv_rhs_.setZero();
  cbv_lhs_.setZero();
  cbv_soln_.setZero();
  fit_lhs_.setZero();
  fit_rhs_.setZero();
  fit_soln_.setZero();
  fit_residual_.setZero();
  odometry_residual_.setZero();
  weight_matrix_.setIdentity();

  if (verbose_) {
    matrix_pub_ = node->create_publisher<pr2_mechanism_controllers::msg::OdometryMatrix>("~/odometry_matrix", 1);
    matrix_publisher_ = std::make_unique<RtPub<pr2_mechanism_controllers::msg::OdometryMatrix>>(matrix_pub_);
    debug_pub_ = node->create_publisher<pr2_mechanism_controllers::msg::DebugInfo>("~/debug", 1);
    debug_publisher_ = std::make_unique<RtPub<pr2_mechanism_controllers::msg::DebugInfo>>(debug_pub_);
    debug_publisher_->msg_.timing.resize(3);
    matrix_publisher_->msg_.m.resize(48);
  }
  state_pub_ = node->create_publisher<pr2_mechanism_controllers::msg::BaseOdometryState>("~/state", 1);
  state_publisher_ = std::make_unique<RtPub<pr2_mechanism_controllers::msg::BaseOdometryState>>(state_pub_);
  odometer_pub_ = node->create_publisher<pr2_mechanism_controllers::msg::Odometer>("~/odometer", 1);
  odometer_publisher_ = std::make_unique<RtPub<pr2_mechanism_controllers::msg::Odometer>>(odometer_pub_);
  odom_pub_ = node->create_publisher<nav_msgs::msg::Odometry>("~/" + odom_frame_, 1);
  odometry_publisher_ = std::make_unique<RtPub<nav_msgs::msg::Odometry>>(odom_pub_);
  if (publish_tf_) {
    tf_pub_ = node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SystemDefaultsQoS());
    transform_publisher_ = std::make_unique<RtPub<tf2_msgs::msg::TFMessage>>(tf_pub_);
    transform_publisher_->msg_.transforms.resize(1);
  }
  state_publisher_->msg_.wheel_link_names.resize(base_kin_.num_wheels_);
  state_publisher_->msg_.drive_constraint_errors.resize(base_kin_.num_wheels_);
  state_publisher_->msg_.longitudinal_slip_constraint_errors.resize(base_kin_.num_wheels_);

  RCLCPP_INFO(logger, "%d casters, %d wheels; publishing %s at %.0f Hz, tf %s", base_kin_.num_casters_,
              base_kin_.num_wheels_, odom_pub_->get_topic_name(), odom_publish_rate_, publish_tf_ ? "on" : "off");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration Pr2Odometry::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration Pr2Odometry::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : joint_names_) {
    config.names.push_back(name + "/position");
    config.names.push_back(name + "/velocity");
  }
  for (const auto & caster : base_kin_.caster_) {
    config.names.push_back(caster.joint_name_ + "/calibrated");
  }
  return config;
}

void Pr2Odometry::readJoints()
{
  for (size_t k = 0; k < base_kin_.joints_.size(); ++k) {
    JointData & j = base_kin_.joints_[k];
    j.position_ = state_interfaces_[2 * k].get_optional().value_or(j.position_);
    j.velocity_ = state_interfaces_[2 * k + 1].get_optional().value_or(j.velocity_);
  }
}

bool Pr2Odometry::isInputValid()
{
  // As in ROS 1, where the check below sat after an early "return true".
  return true;
}

controller_interface::CallbackReturn Pr2Odometry::on_activate(const rclcpp_lifecycle::State &)
{
  const size_t calibrated_offset = 2 * base_kin_.joints_.size();
  for (int i = 0; i < base_kin_.num_casters_; i++) {
    if (!(state_interfaces_[calibrated_offset + i].get_optional().value_or(0.0) >= 0.5)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "The Base odometry could not start because the casters were not calibrated "
                   "(%s). Relaunch the odometry after the caster calibration.",
                   base_kin_.caster_[i].joint_name_.c_str());
      return controller_interface::CallbackReturn::FAILURE;  // stays inactive, see the base controller
    }
  }
  // ROS 1 starting(): all times to now. The controller manager's time is only known in
  // update(), so the first update sets them.
  first_update_ = true;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type Pr2Odometry::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  readJoints();
  if (first_update_) {
    first_update_ = false;
    last_time_ = time;
    last_publish_time_ = time;
    last_transform_publish_time_ = time;
    last_state_publish_time_ = time;
    last_odometer_publish_time_ = time;
  }
  if (!isInputValid()) {
    if (verbose_) {
      debug_publisher_->msg_.input_valid = false;
    }
    return controller_interface::return_type::OK;
  } else {
    if (verbose_)
      debug_publisher_->msg_.input_valid = true;
  }
  current_time_ = time;
  auto update_start = std::chrono::steady_clock::now();
  updateOdometry();
  auto publish_start = std::chrono::steady_clock::now();
  double update_time = std::chrono::duration<double>(publish_start - update_start).count();

  if (publish_odom_)
    publish();
  if (publish_odometer_)
    publishOdometer();
  if (publish_state_)
    publishState();
  if (publish_tf_)
    publishTransform();

  double publish_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - publish_start).count();
  if (verbose_) {
    debug_publisher_->msg_.timing[0] = update_time;
    debug_publisher_->msg_.timing[1] = publish_time;
    debug_publisher_->msg_.residual = odometry_residual_max_;
    debug_publisher_->msg_.sequence = static_cast<int32_t>(sequence_);  // wraps like ROS 1's int
    if (debug_publisher_->trylock()) {
      debug_publisher_->unlockAndPublish();
    }
  }
  last_time_ = current_time_;
  sequence_++;
  return controller_interface::return_type::OK;
}

void Pr2Odometry::updateOdometry()
{
  double dt = (current_time_ - last_time_).seconds();
  double theta = odom_.z;
  double costh = cos(theta);
  double sinth = sin(theta);

  computeBaseVelocity();

  double odom_delta_x = (odom_vel_.linear.x * costh - odom_vel_.linear.y * sinth) * dt;
  double odom_delta_y = (odom_vel_.linear.x * sinth + odom_vel_.linear.y * costh) * dt;
  double odom_delta_th = odom_vel_.angular.z * dt;

  odom_.x += odom_delta_x;
  odom_.y += odom_delta_y;
  odom_.z += odom_delta_th;

  odometer_distance_ += sqrt(odom_delta_x * odom_delta_x + odom_delta_y * odom_delta_y);
  odometer_angle_ += fabs(odom_delta_th);
}

void Pr2Odometry::getOdometry(geometry_msgs::msg::Point & odom, geometry_msgs::msg::Twist & odom_vel)
{
  odom = odom_;
  odom_vel = odom_vel_;
}

void Pr2Odometry::getOdometryMessage(nav_msgs::msg::Odometry & msg)
{
  msg.header.frame_id = odom_frame_;
  msg.header.stamp = current_time_;
  msg.pose.pose.position.x = odom_.x;
  msg.pose.pose.position.y = odom_.y;
  msg.pose.pose.position.z = 0.0;
  // tf::Quaternion::setRPY(0, 0, yaw)
  msg.pose.pose.orientation.x = 0.0;
  msg.pose.pose.orientation.y = 0.0;
  msg.pose.pose.orientation.z = sin(odom_.z / 2.0);
  msg.pose.pose.orientation.w = cos(odom_.z / 2.0);
  msg.twist.twist = odom_vel_;
  populateCovariance(odometry_residual_max_, msg);
}

void Pr2Odometry::populateCovariance(const double &, nav_msgs::msg::Odometry & msg)
{
  double odom_multiplier = 1.0;
  if (fabs(odom_vel_.linear.x) <= 1e-8 && fabs(odom_vel_.linear.y) <= 1e-8 && fabs(odom_vel_.angular.z) <= 1e-8) {
    // nav_msgs::Odometry::_pose_type::_covariance_type
    msg.pose.covariance[0] = 1e-12;
    msg.pose.covariance[7] = 1e-12;
    msg.pose.covariance[35] = 1e-12;
    msg.pose.covariance[1] = 1e-12;
    msg.pose.covariance[6] = 1e-12;
    msg.pose.covariance[31] = 1e-12;
    msg.pose.covariance[11] = 1e-12;
    msg.pose.covariance[30] = 1e-12;
    msg.pose.covariance[5] = 1e-12;
  } else {
    msg.pose.covariance[0] = odom_multiplier * pow(sigma_x_, 2);
    msg.pose.covariance[7] = odom_multiplier * pow(sigma_y_, 2);
    msg.pose.covariance[35] = odom_multiplier * pow(sigma_theta_, 2);
    msg.pose.covariance[1] = odom_multiplier * cov_x_y_;
    msg.pose.covariance[6] = odom_multiplier * cov_x_y_;
    msg.pose.covariance[31] = odom_multiplier * cov_y_theta_;
    msg.pose.covariance[11] = odom_multiplier * cov_y_theta_;
    msg.pose.covariance[30] = odom_multiplier * cov_x_theta_;
    msg.pose.covariance[5] = odom_multiplier * cov_x_theta_;
  }
  msg.pose.covariance[14] = DBL_MAX;
  msg.pose.covariance[21] = DBL_MAX;
  msg.pose.covariance[28] = DBL_MAX;
  msg.twist.covariance = msg.pose.covariance;
}

void Pr2Odometry::getOdometry(double & x, double & y, double & yaw, double & vx, double & vy, double & vw)
{
  x = odom_.x;
  y = odom_.y;
  yaw = odom_.z;
  vx = odom_vel_.linear.x;
  vy = odom_vel_.linear.y;
  vw = odom_vel_.angular.z;
}

void Pr2Odometry::computeBaseVelocity()
{
  double steer_angle, wheel_speed, costh, sinth;
  geometry_msgs::msg::Point wheel_position;
  for (int i = 0; i < base_kin_.num_wheels_; i++) {
    base_kin_.wheel_[i].updatePosition();
    steer_angle = base_kin_.wheel_[i].parent_->joint_->position_;
    wheel_position = base_kin_.wheel_[i].position_;
    costh = cos(steer_angle);
    sinth = sin(steer_angle);
    wheel_speed = getCorrectedWheelSpeed(i);

    cbv_rhs_(i * 2, 0) = base_kin_.wheel_[i].wheel_radius_ * wheel_speed;
    cbv_rhs_(i * 2 + 1, 0) = 0;

    cbv_lhs_(i * 2, 0) = costh;
    cbv_lhs_(i * 2, 1) = sinth;
    cbv_lhs_(i * 2, 2) = -costh * wheel_position.y + sinth * wheel_position.x;
    cbv_lhs_(i * 2 + 1, 0) = -sinth;
    cbv_lhs_(i * 2 + 1, 1) = costh;
    cbv_lhs_(i * 2 + 1, 2) = sinth * wheel_position.y + costh * wheel_position.x;
  }
  cbv_soln_ = iterativeLeastSquares(cbv_lhs_, cbv_rhs_, ils_max_iterations_);

  odometry_residual_ = cbv_lhs_ * cbv_soln_ - cbv_rhs_;
  odometry_residual_max_ = odometry_residual_.array().abs().maxCoeff();
  odom_vel_.linear.x = cbv_soln_(0, 0);
  odom_vel_.linear.y = cbv_soln_(1, 0);
  odom_vel_.angular.z = cbv_soln_(2, 0);
}

double Pr2Odometry::getCorrectedWheelSpeed(const int & index)
{
  double wheel_speed;
  geometry_msgs::msg::Twist caster_local_vel;
  geometry_msgs::msg::Twist wheel_local_vel;
  caster_local_vel.angular.z = base_kin_.wheel_[index].parent_->joint_->velocity_ * caster_calibration_multiplier_;
  wheel_local_vel = base_kin_.pointVel2D(base_kin_.wheel_[index].offset_, caster_local_vel);
  wheel_speed = base_kin_.wheel_[index].joint_->velocity_ - wheel_local_vel.linear.x / (base_kin_.wheel_[index].wheel_radius_);
  return wheel_speed;
}

OdomMatrix3x1 Pr2Odometry::iterativeLeastSquares(const OdomMatrix16x3 & lhs, const OdomMatrix16x1 & rhs,
                                                 const int & max_iter)
{
  weight_matrix_.setIdentity();
  double svd_time = 0.0;
  bool pub_matrix = false;
  std::chrono::steady_clock::time_point tmp_start;

  for (int i = 0; i < max_iter; i++) {
    fit_lhs_ = weight_matrix_ * lhs;
    fit_rhs_ = weight_matrix_ * rhs;

    if (verbose_)
      tmp_start = std::chrono::steady_clock::now();
    // ROS 1: JacobiSVD<MatrixXf> with thin U and V. Fixed size needs full U and V (Eigen only
    // offers thin ones for dynamic column counts); the least squares solution is the same.
    Eigen::JacobiSVD<OdomMatrix16x3> svdOfFit(fit_lhs_, Eigen::ComputeFullU | Eigen::ComputeFullV);
    fit_soln_ = svdOfFit.solve(fit_rhs_);

    if (verbose_) {
      svd_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - tmp_start).count();
      debug_publisher_->msg_.timing[2] = svd_time;
      if (svd_time > MAX_ALLOWABLE_SVD_TIME) {
        for (int k = 0; k < 48; k++) {
          int i_index = k / 3;
          int j_index = k - i_index * 3;
          matrix_publisher_->msg_.m[k] = fit_lhs_(i_index, j_index);  // ROS 1 indexed m with i
        }
        pub_matrix = true;
      }
      if (pub_matrix) {
        if (matrix_publisher_->trylock())
          matrix_publisher_->unlockAndPublish();
        break;
      }
    }

    fit_residual_ = rhs - lhs * fit_soln_;

    if (odometry_residual_.array().abs().maxCoeff() <= ODOMETRY_THRESHOLD) {
      break;
    }

    for (int j = 0; j < base_kin_.num_wheels_; j++) {
      int fw = 2 * j;
      int sw = fw + 1;
      if (fabs(fit_residual_(fw, 0)) > fabs(fit_residual_(sw, 0))) {
        fit_residual_(fw, 0) = fabs(fit_residual_(fw, 0));
        fit_residual_(sw, 0) = fit_residual_(fw, 0);
      } else {
        fit_residual_(fw, 0) = fabs(fit_residual_(sw, 0));
        fit_residual_(sw, 0) = fit_residual_(fw, 0);
      }
    }
    weight_matrix_ = findWeightMatrix(fit_residual_);
  }
  return fit_soln_;
}

OdomMatrix16x16 Pr2Odometry::findWeightMatrix(const OdomMatrix16x1 & residual)
{
  w_fit.setIdentity();
  double g_sigma = 0.1;

  for (int i = 0; i < 2 * base_kin_.num_wheels_; i++) {
    w_fit(i, i) = sqrt(exp(-pow(residual(i, 0), 2) / (2 * g_sigma * g_sigma)));
  }
  return w_fit;
}

void Pr2Odometry::publishOdometer()
{
  if (fabs((last_odometer_publish_time_ - current_time_).seconds()) < expected_odometer_publish_time_)
    return;
  if (odometer_publisher_->trylock()) {
    odometer_publisher_->msg_.distance = odometer_distance_;
    odometer_publisher_->msg_.angle = odometer_angle_;
    odometer_publisher_->unlockAndPublish();
    last_odometer_publish_time_ = current_time_;
  }
}

void Pr2Odometry::publishState()
{
  if (fabs((last_state_publish_time_ - current_time_).seconds()) < expected_state_publish_time_)
    return;
  if (state_publisher_->trylock()) {
    for (int i = 0; i < base_kin_.num_wheels_; i++) {
      state_publisher_->msg_.wheel_link_names[i] = base_kin_.wheel_[i].link_name_;
      state_publisher_->msg_.drive_constraint_errors[i] = odometry_residual_(2 * i, 0);
      state_publisher_->msg_.longitudinal_slip_constraint_errors[i] = odometry_residual_(2 * i + 1, 0);
    }
    state_publisher_->msg_.velocity = odom_vel_;
    state_publisher_->unlockAndPublish();
    last_state_publish_time_ = current_time_;
  }
}

void Pr2Odometry::publish()
{
  if (fabs((last_publish_time_ - current_time_).seconds()) < expected_publish_time_)
    return;
  if (odometry_publisher_->trylock()) {
    getOdometryMessage(odometry_publisher_->msg_);
    odometry_publisher_->unlockAndPublish();
    last_publish_time_ = current_time_;
  }
}

void Pr2Odometry::publishTransform()
{
  if (fabs((last_transform_publish_time_ - current_time_).seconds()) < expected_publish_time_)
    return;
  if (transform_publisher_->trylock()) {
    double x(0.), y(0.0), yaw(0.0), vx(0.0), vy(0.0), vyaw(0.0);
    this->getOdometry(x, y, yaw, vx, vy, vyaw);

    geometry_msgs::msg::TransformStamped & out = transform_publisher_->msg_.transforms[0];
    out.header.stamp = current_time_;
    out.header.frame_id = base_footprint_frame_;
    out.child_frame_id = odom_frame_;
    out.transform.translation.x = -x * cos(yaw) - y * sin(yaw);
    out.transform.translation.y = +x * sin(yaw) - y * cos(yaw);
    out.transform.translation.z = 0;
    // tf::Quaternion::setRPY(0, 0, -yaw)
    out.transform.rotation.x = 0.0;
    out.transform.rotation.y = 0.0;
    out.transform.rotation.z = sin(-yaw / 2.0);
    out.transform.rotation.w = cos(-yaw / 2.0);

    transform_publisher_->unlockAndPublish();
    last_transform_publish_time_ = current_time_;
  }
}

}  // namespace controller

PLUGINLIB_EXPORT_CLASS(controller::Pr2Odometry, controller_interface::ControllerInterface)
