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
/* ROS 2 port of Pr2Odometry as a ros2_control controller that only reads state interfaces
 * (caster and wheel position and velocity). The estimate is ROS 1's: per wheel, the measured
 * rolling speed (minus the part the caster's steering causes) and a no-slip constraint give two
 * rows of a 16x3 system for (vx, vy, wz), solved by iteratively reweighted least squares and
 * integrated in the odom frame. Changes (see the CHANGELOG):
 *  - the SVD uses fixed-size matrices (ROS 1: Eigen::MatrixXf), so nothing allocates in the loop;
 *  - the caster calibration check is done on activation, from <caster joint>/calibrated;
 *  - tf_prefix is gone (ROS 2 has none); the optional transform (publish_tf) is still ROS 1's
 *    base_footprint -> odom, i.e. odom as a child of base_footprint;
 *  - the topics live under the controller's node: ~/odom (named by odom_frame as in ROS 1),
 *    ~/state, ~/odometer, and with verbose ~/debug and ~/odometry_matrix.
 */
#ifndef PR2_MECHANISM_CONTROLLERS__PR2_ODOMETRY_H
#define PR2_MECHANISM_CONTROLLERS__PR2_ODOMETRY_H

#include <memory>
#include <string>

#include <Eigen/Core>
#include <Eigen/SVD>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <pr2_mechanism_controllers/base_kinematics.h>
#include <pr2_mechanism_controllers/msg/base_odometry_state.hpp>
#include <pr2_mechanism_controllers/msg/debug_info.hpp>
#include <pr2_mechanism_controllers/msg/odometer.hpp>
#include <pr2_mechanism_controllers/msg/odometry_matrix.hpp>

namespace controller
{

typedef Eigen::Matrix<float, 3, 1> OdomMatrix3x1;
typedef Eigen::Matrix<float, 16, 1> OdomMatrix16x1;
typedef Eigen::Matrix<float, 16, 3> OdomMatrix16x3;
typedef Eigen::Matrix<float, 16, 16> OdomMatrix16x16;

class Pr2Odometry : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  void getOdometry(double & x, double & y, double & yaw, double & vx, double & vy, double & vw);
  void getOdometry(geometry_msgs::msg::Point & odom, geometry_msgs::msg::Twist & odom_vel);
  void getOdometryMessage(nav_msgs::msg::Odometry & msg);

private:
  void readJoints();
  bool isInputValid();
  void updateOdometry();
  void computeBaseVelocity();
  double getCorrectedWheelSpeed(const int & index);
  OdomMatrix3x1 iterativeLeastSquares(const OdomMatrix16x3 & lhs, const OdomMatrix16x1 & rhs, const int & max_iter);
  OdomMatrix16x16 findWeightMatrix(const OdomMatrix16x1 & residual);
  void populateCovariance(const double & residual, nav_msgs::msg::Odometry & msg);
  void publish();
  void publishOdometer();
  void publishState();
  void publishTransform();

  BaseKinematics base_kin_;
  std::vector<std::string> joint_names_;

  double odometer_distance_ = 0.0;
  double odometer_angle_ = 0.0;
  /// x, y and (in z) yaw in the odom frame.
  geometry_msgs::msg::Point odom_;
  geometry_msgs::msg::Twist odom_vel_;
  int ils_max_iterations_ = 3;
  double odometry_residual_max_ = 0.0;
  std::string odom_frame_, base_footprint_frame_, base_link_frame_;

  rclcpp::Time current_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_transform_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_state_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odometer_publish_time_{0, 0, RCL_ROS_TIME};
  double expected_publish_time_ = 0.0;
  double expected_odometer_publish_time_ = 0.0;
  double expected_state_publish_time_ = 0.0;

  double sigma_x_ = 0.002, sigma_y_ = 0.002, sigma_theta_ = 0.017;
  double cov_x_y_ = 0.0, cov_x_theta_ = 0.0, cov_y_theta_ = 0.0;
  bool publish_tf_ = true;
  uint32_t sequence_ = 0;  // unsigned: wraps without undefined behaviour
  bool first_update_ = true;
  bool verbose_ = false, publish_odom_ = true, publish_odometer_ = true, publish_state_ = true;
  double odom_publish_rate_ = 30.0, odometer_publish_rate_ = 1.0, state_publish_rate_ = 1.0;
  double caster_calibration_multiplier_ = 1.0;

  OdomMatrix16x3 cbv_lhs_, fit_lhs_;
  OdomMatrix16x1 cbv_rhs_, fit_residual_, odometry_residual_;
  OdomMatrix16x1 fit_rhs_;
  OdomMatrix16x16 weight_matrix_, w_fit;
  OdomMatrix3x1 cbv_soln_, fit_soln_;

  template <class M>
  using RtPub = realtime_tools::RealtimePublisher<M>;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<pr2_mechanism_controllers::msg::BaseOdometryState>::SharedPtr state_pub_;
  rclcpp::Publisher<pr2_mechanism_controllers::msg::Odometer>::SharedPtr odometer_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<pr2_mechanism_controllers::msg::DebugInfo>::SharedPtr debug_pub_;
  rclcpp::Publisher<pr2_mechanism_controllers::msg::OdometryMatrix>::SharedPtr matrix_pub_;
  std::unique_ptr<RtPub<nav_msgs::msg::Odometry>> odometry_publisher_;
  std::unique_ptr<RtPub<pr2_mechanism_controllers::msg::BaseOdometryState>> state_publisher_;
  std::unique_ptr<RtPub<pr2_mechanism_controllers::msg::Odometer>> odometer_publisher_;
  std::unique_ptr<RtPub<tf2_msgs::msg::TFMessage>> transform_publisher_;
  std::unique_ptr<RtPub<pr2_mechanism_controllers::msg::DebugInfo>> debug_publisher_;
  std::unique_ptr<RtPub<pr2_mechanism_controllers::msg::OdometryMatrix>> matrix_publisher_;
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__PR2_ODOMETRY_H
