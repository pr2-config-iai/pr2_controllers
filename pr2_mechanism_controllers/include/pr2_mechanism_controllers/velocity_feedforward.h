// BSD License, as the rest of pr2_mechanism_controllers (see package.xml).

#ifndef PR2_MECHANISM_CONTROLLERS__VELOCITY_FEEDFORWARD_H
#define PR2_MECHANISM_CONTROLLERS__VELOCITY_FEEDFORWARD_H

#include <geometry_msgs/msg/twist.hpp>

namespace controller
{

/* Speed added to a base velocity command for the wheels, in the command's direction: up to
 * `translation` m/s to the translation and `rotation` rad/s to the rotation. Below
 * `translation_ramp` m/s, or `rotation_ramp` rad/s, the added speed scales down linearly to 0,
 * so commands that are small and keep changing sign are not turned into steps of the full
 * feedforward. With a ramp <= 0 every nonzero command gets the full feedforward, as in ROS 1.
 * The result is limited to max_translational_velocity and max_rotational_velocity. */
class VelocityFeedforward
{
public:
  void configure(double translation, double rotation, double translation_ramp, double rotation_ramp,
                 double max_translational_velocity, double max_rotational_velocity);

  /* The command with the feedforward added. */
  geometry_msgs::msg::Twist apply(const geometry_msgs::msg::Twist & command) const;

private:
  double translation_ = 0.0;
  double rotation_ = 0.0;
  double translation_ramp_ = 0.0;
  double rotation_ramp_ = 0.0;
  double max_translational_velocity_ = 0.5;
  double max_rotational_velocity_ = 10.0;
};

}  // namespace controller

#endif  // PR2_MECHANISM_CONTROLLERS__VELOCITY_FEEDFORWARD_H
