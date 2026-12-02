// BSD License, as the rest of pr2_mechanism_controllers (see package.xml).

#include <pr2_mechanism_controllers/steering_direction.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace controller
{

void SteeringDirection::configure(double caster_radius, double distance_per_radian, double min_turn_rate)
{
  caster_radius_ = caster_radius;
  distance_per_radian_ = distance_per_radian;
  min_turn_rate_ = min_turn_rate;
}

void SteeringDirection::reset(double translation_angle)
{
  direction_ = {std::cos(translation_angle), std::sin(translation_angle), 0.0};
}

void SteeringDirection::update(const geometry_msgs::msg::Twist & command, double dT)
{
  std::array<double, 3> target{command.linear.x, command.linear.y, command.angular.z * caster_radius_};
  const double speed = std::sqrt(target[0] * target[0] + target[1] * target[1] + target[2] * target[2]);
  if (speed <= 0.0) {
    return;
  }
  double cosine = 0.0;
  for (int k = 0; k < 3; ++k) {
    target[k] /= speed;
    cosine += target[k] * direction_[k];
  }
  // A line: the reverse of the command steers the casters the same way.
  if (cosine < 0.0) {
    for (auto & t : target) {
      t = -t;
    }
    cosine = -cosine;
  }
  const double angle = std::acos(std::min(1.0, cosine));
  double max_turn = std::numeric_limits<double>::infinity();
  if (distance_per_radian_ > 0.0) {
    max_turn = std::max(speed / distance_per_radian_, min_turn_rate_) * dT;
  }
  if (angle <= max_turn) {
    direction_ = target;
    return;
  }
  // Rotate towards the target within the plane both span.
  std::array<double, 3> axis;
  double axis_length = 0.0;
  for (int k = 0; k < 3; ++k) {
    axis[k] = target[k] - cosine * direction_[k];
    axis_length += axis[k] * axis[k];
  }
  axis_length = std::sqrt(axis_length);
  double length = 0.0;
  for (int k = 0; k < 3; ++k) {
    direction_[k] = std::cos(max_turn) * direction_[k] + std::sin(max_turn) * axis[k] / axis_length;
    length += direction_[k] * direction_[k];
  }
  length = std::sqrt(length);
  for (auto & d : direction_) {
    d /= length;
  }
}

geometry_msgs::msg::Twist SteeringDirection::twist() const
{
  geometry_msgs::msg::Twist result;
  result.linear.x = direction_[0];
  result.linear.y = direction_[1];
  result.angular.z = direction_[2] / caster_radius_;
  return result;
}

}  // namespace controller
