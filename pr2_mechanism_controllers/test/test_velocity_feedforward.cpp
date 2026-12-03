// BSD License, as the rest of pr2_mechanism_controllers (see package.xml).

#include <gtest/gtest.h>

#include <cmath>

#include <pr2_mechanism_controllers/velocity_feedforward.h>

using controller::VelocityFeedforward;

namespace
{
const double kTranslation = 0.005, kRotation = 0.025, kTranslationRamp = 0.01, kRotationRamp = 0.03;

geometry_msgs::msg::Twist twist(double vx, double vy, double wz)
{
  geometry_msgs::msg::Twist t;
  t.linear.x = vx;
  t.linear.y = vy;
  t.angular.z = wz;
  return t;
}

VelocityFeedforward feedforward(double translation_ramp, double rotation_ramp, double max_translational_velocity = 1.0)
{
  VelocityFeedforward result;
  result.configure(kTranslation, kRotation, translation_ramp, rotation_ramp, max_translational_velocity, 2.0);
  return result;
}
}  // namespace

TEST(VelocityFeedforward, WithoutRampAddsTheFullFeedforwardToAnyCommand)
{
  const geometry_msgs::msg::Twist result = feedforward(0.0, 0.0).apply(twist(0.0, -0.001, 0.002));
  EXPECT_NEAR(result.linear.x, 0.0, 1e-12);
  EXPECT_NEAR(result.linear.y, -0.001 - kTranslation, 1e-12);
  EXPECT_NEAR(result.angular.z, 0.002 + kRotation, 1e-12);
}

TEST(VelocityFeedforward, AboveTheRampAddsTheFullFeedforward)
{
  const geometry_msgs::msg::Twist result =
    feedforward(kTranslationRamp, kRotationRamp).apply(twist(0.03, 0.04, -0.1));
  EXPECT_NEAR(std::hypot(result.linear.x, result.linear.y), 0.05 + kTranslation, 1e-12);
  EXPECT_NEAR(result.linear.y / result.linear.x, 0.04 / 0.03, 1e-12);
  EXPECT_NEAR(result.angular.z, -0.1 - kRotation, 1e-12);
}

TEST(VelocityFeedforward, BelowTheRampScalesTheFeedforwardDown)
{
  const double speed = 0.002, rate = -0.003;
  const geometry_msgs::msg::Twist result =
    feedforward(kTranslationRamp, kRotationRamp).apply(twist(speed, 0.0, rate));
  EXPECT_NEAR(result.linear.x, speed + speed / kTranslationRamp * kTranslation, 1e-12);
  EXPECT_NEAR(result.angular.z, rate + rate / kRotationRamp * kRotation, 1e-12);
}

TEST(VelocityFeedforward, ARampMakesItContinuousThroughZero)
{
  const VelocityFeedforward ramped = feedforward(kTranslationRamp, kRotationRamp);
  const double small = 1e-4;
  EXPECT_LT(ramped.apply(twist(0.0, 0.0, small)).angular.z - ramped.apply(twist(0.0, 0.0, -small)).angular.z,
            4 * small * (1.0 + kRotation / kRotationRamp));
}

TEST(VelocityFeedforward, ZeroCommandStaysZero)
{
  const geometry_msgs::msg::Twist result = feedforward(0.0, 0.0).apply(twist(0.0, 0.0, 0.0));
  EXPECT_EQ(result.linear.x, 0.0);
  EXPECT_EQ(result.linear.y, 0.0);
  EXPECT_EQ(result.angular.z, 0.0);
}

TEST(VelocityFeedforward, KeepsTheVelocityLimit)
{
  const double max_translational_velocity = 0.5;
  const geometry_msgs::msg::Twist result =
    feedforward(0.0, 0.0, max_translational_velocity).apply(twist(max_translational_velocity, 0.0, 0.0));
  EXPECT_NEAR(result.linear.x, max_translational_velocity, 1e-12);
}
