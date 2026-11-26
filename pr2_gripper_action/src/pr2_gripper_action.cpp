/*
 * Copyright (c) 2009, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

// Author: Stuart Glaser

/* ROS 2 port (rclcpp_action). The logic is ROS 1's. ROS 2 actions have no PREEMPTED status and a
 * server can only cancel a goal its client asked to cancel, so:
 *  - a goal replaced by a new one, or dropped because the controller tracks another setpoint,
 *    ends ABORTED (ROS 1: PREEMPTED, through setCanceled);
 *  - a cancel request is accepted for the active goal only (ROS 1 also sent the stop command when
 *    a goal that had already finished was cancelled; ROS 2 does not pass such requests on); the
 *    stop command goes out at once, the goal is marked CANCELED right after the request is answered;
 *  - after the setpoint check drops a goal, that state message is not evaluated further (ROS 1
 *    went on to try to finish the goal again, which actionlib refused; rclcpp_action would throw).
 */
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <pr2_controllers_msgs/action/pr2_gripper_command.hpp>
#include <pr2_controllers_msgs/msg/joint_controller_state.hpp>
#include <pr2_controllers_msgs/msg/pr2_gripper_command.hpp>

using namespace std::chrono_literals;

class Pr2GripperAction : public rclcpp::Node
{
private:
  using Action = pr2_controllers_msgs::action::Pr2GripperCommand;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using GoalHandlePtr = std::shared_ptr<GoalHandle>;
  using ControllerState = pr2_controllers_msgs::msg::JointControllerState;
  using Command = pr2_controllers_msgs::msg::Pr2GripperCommand;

public:
  Pr2GripperAction() :
    rclcpp::Node("gripper_action_node"),
    has_active_goal_(false)
  {
    goal_threshold_ = declare_parameter("goal_threshold", 0.01);
    stall_velocity_threshold_ = declare_parameter("stall_velocity_threshold", 1e-6);
    stall_timeout_ = declare_parameter("stall_timeout", 0.1);

    pub_controller_command_ = create_publisher<Command>("command", 1);
    sub_controller_state_ = create_subscription<ControllerState>(
      "state", 1, [this](ControllerState::ConstSharedPtr msg) { controllerStateCB(msg); });

    watchdog_timer_ = rclcpp::create_timer(this, get_clock(), 1s, [this]() { watchdog(); });

    // Finishes a cancelled goal once the cancel request has been answered (see cancelCB).
    cancel_timer_ = create_wall_timer(1ms, [this]() { finishCancel(); });
    cancel_timer_->cancel();

    action_server_ = rclcpp_action::create_server<Action>(
      this, "gripper_action",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const GoalHandlePtr gh) { return cancelCB(gh); },
      [this](const GoalHandlePtr gh) { goalCB(gh); });
  }

private:
  rclcpp_action::Server<Action>::SharedPtr action_server_;
  rclcpp::Publisher<Command>::SharedPtr pub_controller_command_;
  rclcpp::Subscription<ControllerState>::SharedPtr sub_controller_state_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr cancel_timer_;

  bool has_active_goal_;
  GoalHandlePtr active_goal_;
  GoalHandlePtr canceling_goal_;
  rclcpp::Time goal_received_;

  double min_error_seen_;
  double goal_threshold_;
  double stall_velocity_threshold_;
  double stall_timeout_;
  rclcpp::Time last_movement_time_;

  void watchdog()
  {
    rclcpp::Time now = this->now();

    // Aborts the active goal if the controller does not appear to be active.
    if (has_active_goal_)
    {
      bool should_abort = false;
      if (!last_controller_state_)
      {
        should_abort = true;
        RCLCPP_WARN(get_logger(), "Aborting goal because we have never heard a controller state message.");
      }
      else if ((now - rclcpp::Time(last_controller_state_->header.stamp, now.get_clock_type())) >
               rclcpp::Duration(5s))
      {
        should_abort = true;
        RCLCPP_WARN(get_logger(), "Aborting goal because we haven't heard from the controller in %.3lf seconds",
                    (now - rclcpp::Time(last_controller_state_->header.stamp, now.get_clock_type())).seconds());
      }

      if (should_abort)
      {
        // Marks the current goal as aborted.
        active_goal_->abort(std::make_shared<Action::Result>());
        has_active_goal_ = false;
      }
    }
  }

  void goalCB(GoalHandlePtr gh)
  {
    // Cancels the currently active goal.
    if (has_active_goal_)
    {
      // Marks the current goal as aborted (ROS 1: preempted).
      active_goal_->abort(std::make_shared<Action::Result>());
      has_active_goal_ = false;
    }

    active_goal_ = gh;
    has_active_goal_ = true;
    goal_received_ = now();
    min_error_seen_ = 1e10;

    // Sends the command along to the controller.
    pub_controller_command_->publish(active_goal_->get_goal()->command);
    last_movement_time_ = now();
  }

  rclcpp_action::CancelResponse cancelCB(GoalHandlePtr gh)
  {
    if (has_active_goal_ && active_goal_->get_goal_id() == gh->get_goal_id())
    {
      // Stops the controller.
      if (last_controller_state_)
      {
        Command stop;
        stop.position = last_controller_state_->process_value;
        stop.max_effort = 0.0;
        pub_controller_command_->publish(stop);
      }

      // Marks the current goal as canceled once rclcpp_action has moved it to CANCELING.
      has_active_goal_ = false;
      canceling_goal_ = gh;
      cancel_timer_->reset();
      return rclcpp_action::CancelResponse::ACCEPT;
    }
    return rclcpp_action::CancelResponse::REJECT;
  }

  void finishCancel()
  {
    cancel_timer_->cancel();
    if (canceling_goal_ && canceling_goal_->is_canceling())
    {
      canceling_goal_->canceled(std::make_shared<Action::Result>());
    }
    canceling_goal_.reset();
  }

  ControllerState::ConstSharedPtr last_controller_state_;
  void controllerStateCB(ControllerState::ConstSharedPtr msg)
  {
    last_controller_state_ = msg;
    rclcpp::Time now = this->now();

    if (!has_active_goal_)
      return;

    // Ensures that the controller is tracking my setpoint.
    if (fabs(msg->set_point - active_goal_->get_goal()->command.position) > goal_threshold_)
    {
      if (now - goal_received_ < rclcpp::Duration(1s))
      {
        return;
      }
      else
      {
        RCLCPP_ERROR(get_logger(), "Cancelling goal: Controller is trying to achieve a different setpoint.");
        active_goal_->abort(std::make_shared<Action::Result>());
        has_active_goal_ = false;
        return;
      }
    }


    auto feedback = std::make_shared<Action::Feedback>();
    feedback->position = msg->process_value;
    feedback->effort = msg->command;
    feedback->reached_goal = false;
    feedback->stalled = false;

    auto result = std::make_shared<Action::Result>();
    result->position = msg->process_value;
    result->effort = msg->command;
    result->reached_goal = false;
    result->stalled = false;

    if (fabs(msg->process_value - active_goal_->get_goal()->command.position) < goal_threshold_)
    {
      feedback->reached_goal = true;

      result->reached_goal = true;
      active_goal_->succeed(result);
      has_active_goal_ = false;
    }
    else
    {
      // Determines if the gripper has stalled.
      if (fabs(msg->process_value_dot) > stall_velocity_threshold_)
      {
        last_movement_time_ = this->now();
      }
      else if ((this->now() - last_movement_time_).seconds() > stall_timeout_ &&
               active_goal_->get_goal()->command.max_effort != 0.0)
      {
        feedback->stalled = true;

        result->stalled = true;
        active_goal_->abort(result);
        has_active_goal_ = false;
      }
    }
    active_goal_->publish_feedback(feedback);
  }
};


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Pr2GripperAction>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
