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
/* ROS 2 port: the caster and wheel geometry of the PR2 base, read from the URDF as in ROS 1.
 * The ROS 1 classes pointed into pr2_mechanism_model's JointState; here each caster and wheel
 * points into a JointData of BaseKinematics, which the controllers fill from their state
 * interfaces before and read their effort commands from after the computation.
 */
#ifndef PR2_MECHANISM_CONTROLLERS__BASE_KINEMATICS_H
#define PR2_MECHANISM_CONTROLLERS__BASE_KINEMATICS_H

#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <urdf/model.h>

namespace controller
{
class Caster;
class BaseKinematics;

/// The parts of ROS 1's pr2_mechanism_model::JointState the base controllers use.
struct JointData
{
  double position_ = 0.0;
  double velocity_ = 0.0;
  double measured_effort_ = 0.0;
  double commanded_effort_ = 0.0;
};

class Wheel
{
public:
  JointData * joint_ = nullptr;
  /// Position of the wheel joint relative to its caster (from the URDF joint origin).
  geometry_msgs::msg::Point offset_;
  std::string joint_name_;
  std::string link_name_;
  /// Position of the wheel relative to the base, updated with the caster angle.
  geometry_msgs::msg::Point position_;
  Caster * parent_ = nullptr;
  double wheel_speed_actual_ = 0.0;
  double wheel_speed_cmd_ = 0.0;
  double wheel_speed_error_ = 0.0;
  double wheel_speed_filtered_ = 0.0;
  int direction_multiplier_ = 1;
  int wheel_stuck_ = 0;
  double wheel_radius_ = 0.0;

  bool init(const urdf::Model & model, const std::string & link_name, std::string & error);
  void updatePosition();
};

class Caster
{
public:
  JointData * joint_ = nullptr;
  /// Position of the caster joint relative to the base (from the URDF joint origin).
  geometry_msgs::msg::Point offset_;
  std::string link_name_;
  std::string joint_name_;
  BaseKinematics * parent_ = nullptr;
  int num_children_ = 0;
  double steer_angle_actual_ = 0.0;
  double steer_angle_desired_ = 0.0;
  double steer_velocity_desired_ = 0.0;
  double steer_angle_stored_ = 0.0;
  double caster_position_error_ = 0.0;
  double caster_speed_error_ = 0.0;
  double caster_speed_filtered_ = 0.0;
  double caster_speed_ = 0.0;
  int caster_stuck_ = 0;
  /// Link names of this caster's wheels (URDF child links), in URDF order.
  std::vector<std::string> wheel_link_names_;

  bool init(const urdf::Model & model, const std::string & link_name, std::string & error);
};

class BaseKinematics
{
public:
  /**
   * Reads the casters (caster_names, as in ROS 1 the caster rotation links) and their wheels
   * (the casters' child links) from the URDF. wheel_radius_multiplier scales the radii.
   */
  bool init(const urdf::Model & model, const std::vector<std::string> & caster_names,
            double wheel_radius_multiplier, std::string & error);

  /// Wheel positions for the current caster angles.
  void computeWheelPositions();

  /// Velocity of a point at pos on a body moving with vel (2D).
  geometry_msgs::msg::Twist pointVel2D(const geometry_msgs::msg::Point & pos,
                                       const geometry_msgs::msg::Twist & vel) const;

  /// Joint names: the casters first, then the wheels, as in ROS 1's state message.
  std::vector<std::string> jointNames() const;

  int num_wheels_ = 0;
  int num_casters_ = 0;
  std::vector<Wheel> wheel_;
  std::vector<Caster> caster_;
  /// One per caster, then one per wheel (the order of jointNames()).
  std::vector<JointData> joints_;
  /// Upper limit of the time step used by the base controller (ROS 1: 0.01 s).
  double MAX_DT_ = 0.01;
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__BASE_KINEMATICS_H
