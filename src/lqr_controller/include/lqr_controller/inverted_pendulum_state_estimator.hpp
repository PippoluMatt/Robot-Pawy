#ifndef LQR_CONTROLLER__INVERTED_PENDULUM_STATE_ESTIMATOR_HPP_
#define LQR_CONTROLLER__INVERTED_PENDULUM_STATE_ESTIMATOR_HPP_

#include <cmath>
#include <optional>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace lqr_controller
{

constexpr double kMinimumQuaternionNormSquared = 1e-24;

struct InvertedPendulumState
{
  double body_pitch = 0.0;
  double body_pitch_rate = 0.0;
  double wheel_position = 0.0;
  double wheel_velocity = 0.0;
};

struct ImuStateSample
{
  double orientation_x = 0.0;
  double orientation_y = 0.0;
  double orientation_z = 0.0;
  double orientation_w = 1.0;
  double angular_velocity_x = 0.0;
  double angular_velocity_y = 0.0;
  double angular_velocity_z = 0.0;
};

struct WheelStateSample
{
  double left_position = 0.0;
  double left_velocity = 0.0;
  double right_position = 0.0;
  double right_velocity = 0.0;
};

namespace detail
{

inline bool is_finite(const double value) noexcept
{
  return std::isfinite(value);
}

inline bool imu_sample_is_finite(const ImuStateSample & sample) noexcept
{
  return is_finite(sample.orientation_x) &&
         is_finite(sample.orientation_y) &&
         is_finite(sample.orientation_z) &&
         is_finite(sample.orientation_w) &&
         is_finite(sample.angular_velocity_x) &&
         is_finite(sample.angular_velocity_y) &&
         is_finite(sample.angular_velocity_z);
}

inline bool wheel_sample_is_finite(const WheelStateSample & sample) noexcept
{
  return is_finite(sample.left_position) &&
         is_finite(sample.left_velocity) &&
         is_finite(sample.right_position) &&
         is_finite(sample.right_velocity);
}

inline std::optional<double> compute_pitch(const ImuStateSample & sample) noexcept
{
  if (
    !is_finite(sample.orientation_x) ||
    !is_finite(sample.orientation_y) ||
    !is_finite(sample.orientation_z) ||
    !is_finite(sample.orientation_w))
  {
    return std::nullopt;
  }

  tf2::Quaternion quaternion{
    sample.orientation_x,
    sample.orientation_y,
    sample.orientation_z,
    sample.orientation_w};

  if (quaternion.length2() < kMinimumQuaternionNormSquared) {
    return std::nullopt;
  }

  quaternion.normalize();

  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

  if (!is_finite(roll) || !is_finite(pitch) || !is_finite(yaw)) {
    return std::nullopt;
  }

  return pitch;
}

inline std::optional<double> compute_pitch_rate(
  const ImuStateSample & sample) noexcept
{
  if (!is_finite(sample.angular_velocity_y)) {
    return std::nullopt;
  }

  return sample.angular_velocity_y;
}

}  // namespace detail

inline std::optional<InvertedPendulumState> estimate_inverted_pendulum_state(
  const ImuStateSample & imu_sample,
  const WheelStateSample & wheel_sample) noexcept
{
  if (
    !detail::imu_sample_is_finite(imu_sample) ||
    !detail::wheel_sample_is_finite(wheel_sample))
  {
    return std::nullopt;
  }

  const auto pitch = detail::compute_pitch(imu_sample);
  if (!pitch.has_value()) {
    return std::nullopt;
  }

  const auto pitch_rate = detail::compute_pitch_rate(imu_sample);
  if (!pitch_rate.has_value()) {
    return std::nullopt;
  }

  return InvertedPendulumState{
    *pitch,
    *pitch_rate,
    0.5 * (wheel_sample.left_position + wheel_sample.right_position),
    0.5 * (wheel_sample.left_velocity + wheel_sample.right_velocity)};
}

}  // namespace lqr_controller

#endif  // LQR_CONTROLLER__INVERTED_PENDULUM_STATE_ESTIMATOR_HPP_
