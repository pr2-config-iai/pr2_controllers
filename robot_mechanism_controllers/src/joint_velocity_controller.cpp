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

/* ROS 2 port, see joint_velocity_controller.h. */
#include "robot_mechanism_controllers/joint_velocity_controller.h"

namespace controller
{

bool JointVelocityController::init(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
                                   const std::string & pid_prefix)
{
  return pid_controller_.init(node, pid_prefix);
}

void JointVelocityController::init(const Ros1Pid & pid, const rclcpp::Time & now)
{
  pid_controller_ = pid;
  last_time_ns_ = now.nanoseconds();
}

void JointVelocityController::starting()
{
  command_ = 0.0;
  pid_controller_.reset();
}

double JointVelocityController::update(const rclcpp::Time & time, double velocity)
{
  double error = command_ - velocity;
  // In nanoseconds, as ros::Duration: a double of the epoch seconds would round dt to ~0.2 us.
  const double dt = static_cast<double>(time.nanoseconds() - last_time_ns_) * 1e-9;
  double command = pid_controller_.computeCommand(error, dt);
  last_time_ns_ = time.nanoseconds();
  return command;
}

}  // namespace controller
