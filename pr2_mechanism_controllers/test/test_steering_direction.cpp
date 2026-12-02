// BSD License, as the rest of pr2_mechanism_controllers (see package.xml).

#include <gtest/gtest.h>

#include <cmath>

#include <pr2_mechanism_controllers/steering_direction.h>

using controller::SteeringDirection;

namespace
{
const double kCasterRadius = std::hypot(0.2246, 0.2246);

geometry_msgs::msg::Twist twist(double vx, double vy, double wz)
{
  geometry_msgs::msg::Twist t;
  t.linear.x = vx;
  t.linear.y = vy;
  t.angular.z = wz;
  return t;
}

// Angle of the direction's translation, in the base frame.
double translationAngle(const SteeringDirection & direction)
{
  const geometry_msgs::msg::Twist t = direction.twist();
  return std::atan2(t.linear.y, t.linear.x);
}

SteeringDirection forwardSteering(double distance_per_radian, double min_turn_rate = 0.0)
{
  SteeringDirection direction;
  direction.configure(kCasterRadius, distance_per_radian, min_turn_rate);
  direction.reset(0.0);
  return direction;
}
}  // namespace

TEST(SteeringDirection, WithoutLimitFollowsTheCommandAtOnce)
{
  SteeringDirection direction = forwardSteering(0.0);
  direction.update(twist(0.0, 0.001, 0.0), 0.001);
  EXPECT_NEAR(translationAngle(direction), M_PI / 2, 1e-12);
}

TEST(SteeringDirection, TurnsByTheCommandedDistanceOverTheDistancePerRadian)
{
  const double distance_per_radian = 0.01;
  SteeringDirection direction = forwardSteering(distance_per_radian);
  const double speed = 0.02, dT = 0.001;
  const int cycles = 500;  // 1 cm commanded: 1 rad
  for (int k = 0; k < cycles; ++k) {
    direction.update(twist(0.0, speed, 0.0), dT);
  }
  EXPECT_NEAR(translationAngle(direction), speed * dT * cycles / distance_per_radian, 1e-9);
}

TEST(SteeringDirection, ReachesTheCommandAndStaysThere)
{
  SteeringDirection direction = forwardSteering(0.01);
  for (int k = 0; k < 2000; ++k) {
    direction.update(twist(0.0, 0.02, 0.0), 0.001);
  }
  EXPECT_NEAR(translationAngle(direction), M_PI / 2, 1e-12);
}

TEST(SteeringDirection, ReversingCostsNoTurn)
{
  SteeringDirection direction = forwardSteering(0.01);
  direction.update(twist(-0.001, 0.0, 0.0), 0.001);
  const geometry_msgs::msg::Twist t = direction.twist();
  EXPECT_NEAR(std::fabs(t.linear.x), 1.0, 1e-12);
  EXPECT_NEAR(t.linear.y, 0.0, 1e-12);
  EXPECT_NEAR(t.angular.z, 0.0, 1e-12);
}

TEST(SteeringDirection, SmallCommandsInChangingDirectionsBarelyTurnIt)
{
  SteeringDirection direction = forwardSteering(0.01);
  const double speed = 0.002, dT = 0.001;
  for (int k = 0; k < 1000; ++k) {
    // forward left and forward right: left and right alone would be the same line
    const double angle = (k % 2 == 0 ? 1.0 : -1.0) * M_PI / 4;
    direction.update(twist(speed * std::cos(angle), speed * std::sin(angle), 0.0), dT);
  }
  EXPECT_LE(std::fabs(translationAngle(direction)), speed * dT / 0.01);
}

TEST(SteeringDirection, MinTurnRateTurnsItAtLeastThatFast)
{
  const double min_turn_rate = 0.5;
  SteeringDirection direction = forwardSteering(0.01, min_turn_rate);
  const double dT = 0.001;
  for (int k = 0; k < 1000; ++k) {
    direction.update(twist(0.0, 1e-4, 0.0), dT);
  }
  EXPECT_NEAR(translationAngle(direction), min_turn_rate * dT * 1000, 1e-9);
}

TEST(SteeringDirection, TurningOnTheSpotSteersForTheRotation)
{
  SteeringDirection direction = forwardSteering(0.01);
  for (int k = 0; k < 1000; ++k) {
    direction.update(twist(0.0, 0.0, 0.3), 0.001);
  }
  const geometry_msgs::msg::Twist t = direction.twist();
  EXPECT_NEAR(t.linear.x, 0.0, 1e-12);
  EXPECT_NEAR(t.linear.y, 0.0, 1e-12);
  EXPECT_NEAR(t.angular.z * kCasterRadius, 1.0, 1e-12);
}

TEST(SteeringDirection, ZeroCommandKeepsIt)
{
  SteeringDirection direction = forwardSteering(0.01);
  direction.update(twist(0.0, 0.0, 0.0), 0.001);
  EXPECT_NEAR(translationAngle(direction), 0.0, 1e-12);
}
