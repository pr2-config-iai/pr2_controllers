// Checks of the ROS 1 replicas (Pid, transfer function filter) and of BaseKinematics on a URDF
// with the PR2's base geometry.
#include <gtest/gtest.h>

#include <cmath>

#include <pr2_mechanism_controllers/base_kinematics.h>
#include <pr2_mechanism_controllers/ros1_compat.h>

using controller::BaseKinematics;
using controller::Ros1Pid;
using controller::TransferFunctionFilter;

TEST(Ros1Compat, FilterIsHalfNewHalfOld)
{
  // pr2_base_controller2.yaml: a [1.0, -0.5], b [0.5] -> y[n] = 0.5 x[n] + 0.5 y[n-1].
  TransferFunctionFilter f;
  std::string error;
  ASSERT_TRUE(f.configure({1.0, -0.5}, {0.5}, 2, error)) << error;
  std::vector<double> v{2.0, -4.0};
  f.update(v, v);  // in place, as the controller calls it
  EXPECT_DOUBLE_EQ(v[0], 1.0);
  EXPECT_DOUBLE_EQ(v[1], -2.0);
  v = {2.0, 0.0};
  f.update(v, v);
  EXPECT_DOUBLE_EQ(v[0], 1.5);
  EXPECT_DOUBLE_EQ(v[1], -1.0);
  f.reset();
  v = {2.0, 0.0};
  f.update(v, v);
  EXPECT_DOUBLE_EQ(v[0], 1.0);
}

TEST(Ros1Compat, FilterNormalizesByA0)
{
  TransferFunctionFilter f;
  std::string error;
  ASSERT_TRUE(f.configure({2.0, -1.0}, {1.0, 1.0}, 1, error)) << error;  // y = 0.5x + 0.5x1 + 0.5y1
  std::vector<double> in{1.0}, out(1);
  f.update(in, out);
  EXPECT_DOUBLE_EQ(out[0], 0.5);
  f.update(in, out);
  EXPECT_DOUBLE_EQ(out[0], 1.25);
  EXPECT_FALSE(f.configure({0.0}, {1.0}, 1, error));
}

TEST(Ros1Compat, PidLikeNoetic)
{
  Ros1Pid pid;
  pid.p_gain = 100.0;
  pid.i_gain = 10.0;
  pid.d_gain = 11.0;
  pid.i_max = 1.0;
  pid.i_min = -1.0;
  EXPECT_DOUBLE_EQ(pid.computeCommand(0.5, -2.0, 0.001), 50.0 + 10.0 * 0.0005 - 22.0);
  // The integral is clamped as a term (i_gain * i_error), but i_error keeps growing (no antiwindup).
  for (int k = 0; k < 1000; ++k) pid.computeCommand(1.0, 0.0, 0.001);
  EXPECT_DOUBLE_EQ(pid.computeCommand(0.0, 0.0, 0.001), 1.0);
  EXPECT_DOUBLE_EQ(pid.computeCommand(0.0, 0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(pid.computeCommand(NAN, 0.0, 0.001), 0.0);
}

namespace
{
// One front left caster with its two wheels, origins and wheel radius as in the PR2 URDF.
const char * kUrdf = R"(<?xml version="1.0"?>
<robot name="base">
  <link name="base_link"/>
  <joint name="fl_caster_rotation_joint" type="continuous">
    <parent link="base_link"/><child link="fl_caster_rotation_link"/>
    <origin rpy="0 0 0" xyz="0.2246 0.2246 0.0282"/><axis xyz="0 0 1"/>
  </joint>
  <link name="fl_caster_rotation_link"/>
  <joint name="fl_caster_l_wheel_joint" type="continuous">
    <parent link="fl_caster_rotation_link"/><child link="fl_caster_l_wheel_link"/>
    <origin rpy="0 0 0" xyz="0 0.049 0"/><axis xyz="0 1 0"/>
  </joint>
  <link name="fl_caster_l_wheel_link">
    <collision><geometry><cylinder length="0.034" radius="0.074792"/></geometry></collision>
  </link>
  <joint name="fl_caster_r_wheel_joint" type="continuous">
    <parent link="fl_caster_rotation_link"/><child link="fl_caster_r_wheel_link"/>
    <origin rpy="0 0 0" xyz="0 -0.049 0"/><axis xyz="0 1 0"/>
  </joint>
  <link name="fl_caster_r_wheel_link">
    <collision><geometry><cylinder length="0.034" radius="0.074792"/></geometry></collision>
  </link>
</robot>)";
}  // namespace

TEST(BaseKinematics, ReadsCastersAndWheels)
{
  urdf::Model model;
  ASSERT_TRUE(model.initString(kUrdf));
  BaseKinematics kin;
  std::string error;
  ASSERT_TRUE(kin.init(model, {"fl_caster_rotation_link"}, 1.0, error)) << error;
  ASSERT_EQ(kin.num_casters_, 1);
  ASSERT_EQ(kin.num_wheels_, 2);
  EXPECT_EQ(kin.caster_[0].joint_name_, "fl_caster_rotation_joint");
  EXPECT_DOUBLE_EQ(kin.caster_[0].offset_.x, 0.2246);
  EXPECT_DOUBLE_EQ(kin.wheel_[0].wheel_radius_, 0.074792);
  EXPECT_EQ(kin.wheel_[0].parent_, &kin.caster_[0]);
  EXPECT_EQ(kin.wheel_[1].joint_, &kin.joints_[2]);
  std::vector<std::string> names = kin.jointNames();
  ASSERT_EQ(names.size(), 3u);
  EXPECT_EQ(names[0], "fl_caster_rotation_joint");

  // Wheel positions follow the caster angle.
  kin.joints_[0].position_ = M_PI / 2;
  kin.computeWheelPositions();
  double yl = kin.wheel_[0].offset_.y;  // URDF child order decides which wheel is first
  EXPECT_NEAR(kin.wheel_[0].position_.x, 0.2246 - yl, 1e-12);
  EXPECT_NEAR(kin.wheel_[0].position_.y, 0.2246, 1e-12);

  geometry_msgs::msg::Twist v;
  v.linear.x = 0.1;
  v.angular.z = 0.5;
  geometry_msgs::msg::Point p;
  p.x = 0.2;
  p.y = -0.3;
  geometry_msgs::msg::Twist r = kin.pointVel2D(p, v);
  EXPECT_DOUBLE_EQ(r.linear.x, 0.1 + 0.3 * 0.5);
  EXPECT_DOUBLE_EQ(r.linear.y, 0.2 * 0.5);

  EXPECT_TRUE(kin.init(model, {"fl_caster_rotation_link"}, 1.1, error));
  EXPECT_NEAR(kin.wheel_[0].wheel_radius_, 0.074792 * 1.1, 1e-15);
  EXPECT_FALSE(kin.init(model, {"nope"}, 1.0, error));
}
