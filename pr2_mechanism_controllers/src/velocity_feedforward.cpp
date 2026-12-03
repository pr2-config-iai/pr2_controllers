// BSD License, as the rest of pr2_mechanism_controllers (see package.xml).

#include <pr2_mechanism_controllers/velocity_feedforward.h>

#include <algorithm>
#include <cmath>

namespace controller
{

namespace
{
const double EPS = 1e-5;

// Speed of a command of the given magnitude after adding feedforward, ramped in below `ramp`.
double withFeedforward(double magnitude, double feedforward, double ramp, double max_velocity)
{
  if (magnitude <= EPS) {
    return magnitude;
  }
  const double share = ramp > 0.0 ? std::min(1.0, magnitude / ramp) : 1.0;
  return std::min(magnitude + share * feedforward, max_velocity);
}
}  // namespace

void VelocityFeedforward::configure(double translation, double rotation, double translation_ramp,
                                    double rotation_ramp, double max_translational_velocity,
                                    double max_rotational_velocity)
{
  translation_ = translation;
  rotation_ = rotation;
  translation_ramp_ = translation_ramp;
  rotation_ramp_ = rotation_ramp;
  max_translational_velocity_ = max_translational_velocity;
  max_rotational_velocity_ = max_rotational_velocity;
}

geometry_msgs::msg::Twist VelocityFeedforward::apply(const geometry_msgs::msg::Twist & command) const
{
  geometry_msgs::msg::Twist result = command;
  const double speed = std::hypot(command.linear.x, command.linear.y);
  if (speed > EPS) {
    const double scale =
      withFeedforward(speed, translation_, translation_ramp_, max_translational_velocity_) / speed;
    result.linear.x *= scale;
    result.linear.y *= scale;
  }
  const double rate = std::fabs(command.angular.z);
  if (rate > EPS) {
    result.angular.z = std::copysign(withFeedforward(rate, rotation_, rotation_ramp_, max_rotational_velocity_),
                                     command.angular.z);
  }
  return result;
}

}  // namespace controller
