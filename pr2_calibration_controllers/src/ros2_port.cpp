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
#include "pr2_calibration_controllers/ros2_port.h"

#include <cstdlib>

#include <tinyxml2.h>

namespace controller
{
namespace calibration
{

namespace
{
const tinyxml2::XMLElement * findTransmission(const tinyxml2::XMLDocument & doc, const std::string & name)
{
  const tinyxml2::XMLElement * root = doc.RootElement();
  if (!root) {
    return nullptr;
  }
  for (const auto * t = root->FirstChildElement("transmission"); t; t = t->NextSiblingElement("transmission")) {
    const char * n = t->Attribute("name");
    if (n && name == n) {
      return t;
    }
  }
  return nullptr;
}

bool hasNamedDescendant(const tinyxml2::XMLElement * e, const char * tag, const std::string & name)
{
  for (const auto * c = e->FirstChildElement(); c; c = c->NextSiblingElement()) {
    const char * n = c->Attribute("name");
    if (std::string(c->Name()) == tag && n && name == n) {
      return true;
    }
    if (hasNamedDescendant(c, tag, name)) {
      return true;
    }
  }
  return false;
}
}  // namespace

bool hasTransmission(const std::string & urdf, const std::string & name)
{
  tinyxml2::XMLDocument doc;
  return doc.Parse(urdf.c_str()) == tinyxml2::XML_SUCCESS && findTransmission(doc, name) != nullptr;
}

bool hasActuator(const std::string & urdf, const std::string & name)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf.c_str()) != tinyxml2::XML_SUCCESS || !doc.RootElement()) {
    return false;
  }
  const auto * root = doc.RootElement();
  for (const auto * t = root->FirstChildElement("transmission"); t; t = t->NextSiblingElement("transmission")) {
    for (const char * tag : {"actuator", "rightActuator", "leftActuator", "gap_actuator"}) {
      if (hasNamedDescendant(t, tag, name)) {
        return true;
      }
    }
  }
  return false;
}

bool WristTransmissionMath::parse(const std::string & urdf, const std::string & name, std::string & error)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf.c_str()) != tinyxml2::XML_SUCCESS) {
    error = "could not parse the robot description";
    return false;
  }
  const tinyxml2::XMLElement * t = findTransmission(doc, name);
  if (!t) {
    error = "no transmission \"" + name + "\"";
    return false;
  }
  auto reduction = [&](const char * tag, double & out) {
    const tinyxml2::XMLElement * e = t->FirstChildElement(tag);
    const char * r = e ? e->Attribute("mechanicalReduction") : nullptr;
    if (!r) {
      error = std::string("transmission \"") + name + "\" has no " + tag + " with a mechanicalReduction";
      return false;
    }
    out = std::atof(r);  // as WristTransmission::initXml
    return true;
  };
  if (!reduction("rightActuator", actuator_reduction[RIGHT_MOTOR]) ||
      !reduction("leftActuator", actuator_reduction[LEFT_MOTOR]) ||
      !reduction("flexJoint", joint_reduction[FLEX_JOINT]) || !reduction("rollJoint", joint_reduction[ROLL_JOINT])) {
    return false;
  }
  auto offset = [&](const char * tag, double & out) {
    const char * o = t->FirstChildElement(tag)->Attribute("offset");
    if (!o) {
      out = 0.0;
      return true;
    }
    char * end = nullptr;
    out = std::strtod(o, &end);
    if (end == o) {
      error = std::string("cannot convert the offset of ") + tag + " to floating point";
      return false;
    }
    return true;
  };
  return offset("flexJoint", joint_offset[FLEX_JOINT]) && offset("rollJoint", joint_offset[ROLL_JOINT]);
}

void WristTransmissionMath::propagatePosition(const double as[2], double js[2]) const
{
  js[0] = ((as[0] / actuator_reduction[0] - as[1] / actuator_reduction[1]) / (2 * joint_reduction[0])) + 0.0 +
          joint_offset[0];
  js[1] = ((-as[0] / actuator_reduction[0] - as[1] / actuator_reduction[1]) / (2 * joint_reduction[1])) + 0.0 +
          joint_offset[1];
}

void WristTransmissionMath::propagatePositionBackwards(const double js[2], double as[2]) const
{
  as[0] = (((js[0] - 0.0 - joint_offset[0]) * joint_reduction[0] - (js[1] - 0.0 - joint_offset[1]) * joint_reduction[1]) *
           actuator_reduction[0]);
  as[1] = ((-(js[0] - 0.0 - joint_offset[0]) * joint_reduction[0] - (js[1] - 0.0 - joint_offset[1]) * joint_reduction[1]) *
           actuator_reduction[1]);
}

void CalibratedPublisher::init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  pub_ = node->create_publisher<std_msgs::msg::Empty>("~/calibrated", 1);
  rt_pub_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Empty>>(pub_);
  last_publish_time_ns_ = 0;
}

void CalibratedPublisher::publish(const rclcpp::Time & time)
{
  if (rt_pub_ && last_publish_time_ns_ + 500000000LL < time.nanoseconds()) {
    if (rt_pub_->trylock()) {
      last_publish_time_ns_ = time.nanoseconds();
      rt_pub_->unlockAndPublish();
    }
  }
}

}  // namespace calibration
}  // namespace controller
