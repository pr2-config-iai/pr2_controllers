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
/* ROS 2 port: URDF access through urdf::Model instead of pr2_mechanism_model::RobotState; the
 * geometry and pointVel2D are unchanged.
 */
#include <pr2_mechanism_controllers/base_kinematics.h>

#include <cmath>

using namespace controller;

bool Wheel::init(const urdf::Model & model, const std::string & link_name, std::string & error)
{
  wheel_stuck_ = 0;
  direction_multiplier_ = 1;
  wheel_speed_filtered_ = 0;
  wheel_speed_error_ = 0;
  wheel_speed_cmd_ = 0;
  wheel_speed_actual_ = 0;

  urdf::LinkConstSharedPtr link = model.getLink(link_name);
  if (!link) {
    error = "Could not find link with name " + link_name;
    return false;
  }
  if (!link->collision) {
    error = "Link " + link_name + " does not have collision description. Add collision description for link to urdf.";
    return false;
  }
  if (!link->collision->geometry) {
    error = "Link " + link_name + " does not have collision geometry description. Add collision geometry description for link to urdf.";
    return false;
  }
  if (link->collision->geometry->type != urdf::Geometry::CYLINDER) {
    error = "Link " + link_name + " does not have cylinder geometry";
    return false;
  }
  wheel_radius_ = (dynamic_cast<urdf::Cylinder *>(link->collision->geometry.get()))->radius;
  link_name_ = link_name;
  joint_name_ = link->parent_joint->name;

  urdf::Vector3 offset = link->parent_joint->parent_to_joint_origin_transform.position;
  offset_.x = offset.x;
  offset_.y = offset.y;
  offset_.z = offset.z;
  return true;
}

bool Caster::init(const urdf::Model & model, const std::string & link_name, std::string & error)
{
  caster_stuck_ = 0;
  caster_speed_ = 0;
  caster_speed_filtered_ = 0;
  caster_speed_error_ = 0;
  caster_position_error_ = 0;
  steer_angle_stored_ = 0;
  steer_velocity_desired_ = 0;
  steer_angle_actual_ = 0;
  num_children_ = 0;

  urdf::LinkConstSharedPtr link = model.getLink(link_name);
  if (!link) {
    error = "Could not find link with name " + link_name;
    return false;
  }
  link_name_ = link_name;
  if (!link->parent_joint) {
    error = "Link " + link_name + " has no parent joint";
    return false;
  }
  joint_name_ = link->parent_joint->name;

  urdf::Vector3 offset = link->parent_joint->parent_to_joint_origin_transform.position;
  offset_.x = offset.x;
  offset_.y = offset.y;
  offset_.z = offset.z;

  wheel_link_names_.clear();
  for (const auto & child : link->child_links) {
    wheel_link_names_.push_back(child->name);
  }
  num_children_ = static_cast<int>(wheel_link_names_.size());
  return true;
}

bool BaseKinematics::init(const urdf::Model & model, const std::vector<std::string> & caster_names,
                          double wheel_radius_multiplier, std::string & error)
{
  MAX_DT_ = 0.01;
  num_wheels_ = 0;
  num_casters_ = 0;
  caster_.clear();
  wheel_.clear();

  // Build all casters and wheels first, then set the pointers: ROS 1 pushed wheels into the
  // vector from Caster::init and fixed up the parent pointers afterwards for the same reason.
  caster_.resize(caster_names.size());
  for (size_t i = 0; i < caster_names.size(); ++i) {
    if (!caster_[i].init(model, caster_names[i], error)) {
      error = "Could not initialize base kinematics: " + error;
      return false;
    }
    for (const auto & wheel_link : caster_[i].wheel_link_names_) {
      Wheel w;
      if (!w.init(model, wheel_link, error)) {
        error = "Could not initialize caster " + caster_names[i] + ": " + error;
        return false;
      }
      wheel_.push_back(w);
    }
  }
  num_casters_ = static_cast<int>(caster_.size());
  num_wheels_ = static_cast<int>(wheel_.size());

  joints_.assign(num_casters_ + num_wheels_, JointData());
  int wheel_counter = 0;
  for (int j = 0; j < num_casters_; j++) {
    caster_[j].parent_ = this;
    caster_[j].joint_ = &joints_[j];
    for (int i = 0; i < caster_[j].num_children_; i++) {
      wheel_[wheel_counter].parent_ = &(caster_[j]);
      wheel_[wheel_counter].joint_ = &joints_[num_casters_ + wheel_counter];
      wheel_[wheel_counter].wheel_radius_ *= wheel_radius_multiplier;
      wheel_counter++;
    }
  }
  return true;
}

void Wheel::updatePosition()
{
  geometry_msgs::msg::Point result = parent_->offset_;
  double costh = cos(parent_->joint_->position_);
  double sinth = sin(parent_->joint_->position_);
  result.x += costh * offset_.x - sinth * offset_.y;
  result.y += sinth * offset_.x + costh * offset_.y;
  result.z = 0.0;
  position_ = result;
}

void BaseKinematics::computeWheelPositions()
{
  for (int i = 0; i < num_wheels_; i++) {
    wheel_[i].updatePosition();
  }
}

geometry_msgs::msg::Twist BaseKinematics::pointVel2D(const geometry_msgs::msg::Point & pos,
                                                     const geometry_msgs::msg::Twist & vel) const
{
  geometry_msgs::msg::Twist result;
  result.linear.x = vel.linear.x - pos.y * vel.angular.z;
  result.linear.y = vel.linear.y + pos.x * vel.angular.z;
  result.angular.z = 0;
  return result;
}

std::vector<std::string> BaseKinematics::jointNames() const
{
  std::vector<std::string> names;
  for (const auto & c : caster_) {
    names.push_back(c.joint_name_);
  }
  for (const auto & w : wheel_) {
    names.push_back(w.joint_name_);
  }
  return names;
}
