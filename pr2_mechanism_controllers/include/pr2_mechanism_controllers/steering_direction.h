// BSD License, as the rest of pr2_mechanism_controllers (see package.xml).

#ifndef PR2_MECHANISM_CONTROLLERS__STEERING_DIRECTION_H
#define PR2_MECHANISM_CONTROLLERS__STEERING_DIRECTION_H

#include <array>

#include <geometry_msgs/msg/twist.hpp>

namespace controller
{

/* The motion of the base that all casters steer for. Keeping one rigid motion for all of them
 * keeps their angles consistent with each other: there is always a motion of the base their
 * wheels can roll along together.
 *
 * The direction is a unit vector of (vx, vy, wz * caster_radius) and counts as a line, so a
 * motion and its reverse steer the casters the same way, as the casters themselves do by rolling
 * backwards. Each update turns it towards the command's direction by at most the distance the
 * command covers in that update divided by distance_per_radian, or by min_turn_rate * dT if that
 * is more. Small commands that keep changing direction, as a controller holding a pose sends,
 * then barely turn the casters, while commands of driving speed turn them as fast as before.
 * With distance_per_radian <= 0 the direction follows the command at once. */
class SteeringDirection
{
public:
  /* caster_radius: distance of the casters from the base's centre, in m, which scales the
   * rotation against the translation. distance_per_radian: commanded distance, in m, for turning
   * the direction by one radian; <= 0 for no limit. min_turn_rate: in rad/s, how fast the
   * direction may always turn, however small the command. */
  void configure(double caster_radius, double distance_per_radian, double min_turn_rate);

  /* Sets the direction to a translation at translation_angle (rad, in the base frame). */
  void reset(double translation_angle);

  /* Turns the direction towards the command's. A command of zero leaves it as it is. */
  void update(const geometry_msgs::msg::Twist & command, double dT);

  /* A twist in the direction, whose (vx, vy, wz * caster_radius) has length 1. */
  geometry_msgs::msg::Twist twist() const;

private:
  double caster_radius_ = 1.0;
  double distance_per_radian_ = 0.0;
  double min_turn_rate_ = 0.0;
  std::array<double, 3> direction_{1.0, 0.0, 0.0};
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__STEERING_DIRECTION_H
