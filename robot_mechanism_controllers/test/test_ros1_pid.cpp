// Ros1Pid and the embedded JointVelocityController against hand-computed Noetic numbers.
#include <gtest/gtest.h>

#include <rclcpp/time.hpp>

#include "robot_mechanism_controllers/joint_velocity_controller.h"
#include "robot_mechanism_controllers/ros1_pid.h"

using controller::JointVelocityController;
using controller::Ros1Pid;

namespace
{
Ros1Pid gains(double p, double i, double d, double i_clamp)
{
  Ros1Pid pid;
  pid.p_gain = p;
  pid.i_gain = i;
  pid.d_gain = d;
  pid.i_max = i_clamp;
  pid.i_min = -i_clamp;
  return pid;
}
}  // namespace

TEST(Ros1Pid, ErrorDtDerivativeFromErrorDifference)
{
  Ros1Pid pid = gains(2.0, 0.0, 0.5, 0.0);
  // First call: no previous error, derivative = the last one (0).
  EXPECT_DOUBLE_EQ(pid.computeCommand(1.0, 0.01), 2.0);
  // Second: (3 - 1) / 0.01 = 200, d term 100.
  EXPECT_DOUBLE_EQ(pid.computeCommand(3.0, 0.01), 6.0 + 100.0);
  // dt 0: nothing, and the history is kept.
  EXPECT_DOUBLE_EQ(pid.computeCommand(5.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(pid.computeCommand(3.0, 0.01), 6.0 + 0.0);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.computeCommand(1.0, 0.01), 2.0);
}

TEST(Ros1Pid, IntegralGrowsPastTheClamp)
{
  // Noetic without antiwindup: i_error is not limited, only the i term.
  Ros1Pid pid = gains(0.0, 1.0, 0.0, 0.5);
  for (int k = 0; k < 10; ++k) pid.computeCommand(1.0, 0.1);
  EXPECT_DOUBLE_EQ(pid.i_error, 1.0);
  EXPECT_DOUBLE_EQ(pid.computeCommand(0.0, 0.1), 0.5);
  // It takes as long to unwind as it was wound up beyond the clamp.
  for (int k = 0; k < 5; ++k) pid.computeCommand(-1.0, 0.1);
  EXPECT_NEAR(pid.computeCommand(0.0, 0.1), 0.5, 1e-12);
  pid.computeCommand(-1.0, 0.1);
  EXPECT_NEAR(pid.computeCommand(0.0, 0.1), 0.4, 1e-12);
}

TEST(JointVelocityController, FirstUpdateIntegratesSinceTheEpochLikeRos1)
{
  // The wrist calibration gains (p 3, i 0.2, i_clamp 2): a single encoder step in the first
  // sample (0.04 rad/s) is enough to hold the i term at the clamp.
  JointVelocityController vc;
  vc.init(gains(3.0, 0.2, 0.0, 2.0), rclcpp::Time(0, 0));
  vc.setCommand(0.0);
  const rclcpp::Time t0(1764240000, 0);  // 2025-11-27, as ros::Time::now()
  EXPECT_NEAR(vc.update(t0, 0.04), -0.12 - 2.0, 1e-9);
  // Standing still afterwards: the i term stays at -2 (about 1.4e7 s to unwind).
  rclcpp::Time t = t0;
  for (int k = 0; k < 1000; ++k) {
    t = t + rclcpp::Duration(0, 1000000);
    EXPECT_NEAR(vc.update(t, 0.0), -2.0, 1e-9);
  }
}

TEST(JointVelocityController, InitWithTimeStartsFromNow)
{
  JointVelocityController vc;
  const rclcpp::Time t0(1764240000, 0);
  vc.init(gains(3.0, 0.2, 0.0, 2.0), t0);
  vc.setCommand(0.0);
  EXPECT_NEAR(vc.update(t0 + rclcpp::Duration(0, 1000000), 0.04), -0.12 - 0.2 * 0.001 * 0.04, 1e-12);
}

TEST(JointVelocityController, DtIsExactAtEpochTimes)
{
  // 1 ms steps at epoch times: the integral must see exactly 1e-3 s each.
  JointVelocityController vc;
  const rclcpp::Time t0(1764240000, 123456789);
  vc.init(gains(0.0, 1.0, 0.0, 1e9), t0);
  vc.setCommand(1.0);
  rclcpp::Time t = t0;
  double effort = 0.0;
  for (int k = 0; k < 1000; ++k) {
    t = t + rclcpp::Duration(0, 1000000);
    effort = vc.update(t, 0.0);
  }
  EXPECT_NEAR(effort, 1.0, 1e-12);
}
