#ifndef KINOVA_POSE_GOAL__IMU_COMPENSATION_HPP_
#define KINOVA_POSE_GOAL__IMU_COMPENSATION_HPP_

#include <algorithm>
#include <cmath>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace kinova_pose_goal
{

inline double angle_delta(double current, double reference)
{
  return std::atan2(std::sin(current - reference), std::cos(current - reference));
}

inline double limit_step(double current, double desired, double maximum_step)
{
  return current + std::clamp(desired - current, -maximum_step, maximum_step);
}

inline double apply_deadband(double value, double deadband)
{
  if (std::abs(value) <= deadband) {
    return 0.0;
  }
  return value - std::copysign(deadband, value);
}

inline tf2::Quaternion world_from_base_orientation(
  const tf2::Quaternion & world_from_sensor,
  const tf2::Quaternion & base_from_sensor)
{
  tf2::Quaternion result = world_from_sensor * base_from_sensor.inverse();
  result.normalize();
  return result;
}

inline tf2::Quaternion base_to_level_target_orientation(
  double baseline_roll, double baseline_pitch, double current_yaw,
  double roll_delta, double pitch_delta)
{
  tf2::Quaternion world_from_base;
  world_from_base.setRPY(
    baseline_roll + roll_delta, baseline_pitch + pitch_delta, current_yaw);
  tf2::Quaternion world_from_target;
  world_from_target.setRPY(baseline_roll, baseline_pitch, current_yaw);
  tf2::Quaternion base_from_target = world_from_base.inverse() * world_from_target;
  base_from_target.normalize();
  return base_from_target;
}

inline tf2::Quaternion world_from_compensated_target(
  double baseline_roll, double baseline_pitch, double current_yaw,
  double roll_delta, double pitch_delta)
{
  tf2::Quaternion world_from_base;
  world_from_base.setRPY(
    baseline_roll + roll_delta, baseline_pitch + pitch_delta, current_yaw);
  world_from_base.normalize();
  tf2::Quaternion world_from_target = world_from_base *
    base_to_level_target_orientation(
    baseline_roll, baseline_pitch, current_yaw, roll_delta, pitch_delta);
  world_from_target.normalize();
  return world_from_target;
}

inline tf2::Vector3 base_vertical_compensation(
  const tf2::Quaternion & world_from_base, double estimated_world_heave)
{
  return tf2::quatRotate(
    world_from_base.inverse(), tf2::Vector3(0.0, 0.0, -estimated_world_heave));
}

struct HeaveParameters
{
  double acceleration_deadband{0.15};
  double velocity_decay_time_constant{0.50};
  double position_decay_time_constant{1.50};
  double max_velocity{0.10};
  double max_position{0.02};
  double max_output_rate{0.05};
};

class HeaveEstimator
{
public:
  explicit HeaveEstimator(const HeaveParameters & parameters = HeaveParameters())
  : parameters_(parameters)
  {
  }

  void reset()
  {
    velocity_ = 0.0;
    position_ = 0.0;
  }

  double update(double vertical_acceleration, double dt, bool enabled)
  {
    if (!enabled || !std::isfinite(vertical_acceleration) || !std::isfinite(dt) || dt <= 0.0) {
      reset();
      return 0.0;
    }

    dt = std::clamp(dt, 1.0e-3, 0.1);
    const double velocity_decay = std::exp(
      -dt / std::max(1.0e-3, parameters_.velocity_decay_time_constant));
    const double position_decay = std::exp(
      -dt / std::max(1.0e-3, parameters_.position_decay_time_constant));

    velocity_ *= velocity_decay;
    position_ *= position_decay;
    velocity_ += apply_deadband(
      vertical_acceleration, parameters_.acceleration_deadband) * dt;
    velocity_ = std::clamp(
      velocity_, -parameters_.max_velocity, parameters_.max_velocity);

    const double desired_position = std::clamp(
      position_ + velocity_ * dt, -parameters_.max_position, parameters_.max_position);
    position_ = limit_step(
      position_, desired_position, parameters_.max_output_rate * dt);
    return position_;
  }

  double velocity() const
  {
    return velocity_;
  }

  double position() const
  {
    return position_;
  }

private:
  HeaveParameters parameters_;
  double velocity_{0.0};
  double position_{0.0};
};

}  // namespace kinova_pose_goal

#endif  // KINOVA_POSE_GOAL__IMU_COMPENSATION_HPP_
