#include <cmath>
#include <gtest/gtest.h>
#include <limits>

#include <tf2/LinearMath/Quaternion.h>

#include "lqr_controller/inverted_pendulum_state_estimator.hpp"

namespace
{

constexpr double kTolerance = 1e-12;

lqr_controller::ImuStateSample make_imu_sample_from_pitch(const double pitch)
{
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, pitch, 0.0);

  lqr_controller::ImuStateSample sample;
  sample.orientation_x = quaternion.x();
  sample.orientation_y = quaternion.y();
  sample.orientation_z = quaternion.z();
  sample.orientation_w = quaternion.w();
  return sample;
}

TEST(InvertedPendulumStateEstimator, DefaultsProduceZeroState)
{
  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    lqr_controller::ImuStateSample{}, lqr_controller::WheelStateSample{});

  ASSERT_TRUE(state.has_value());
  EXPECT_DOUBLE_EQ(0.0, state->body_pitch);
  EXPECT_DOUBLE_EQ(0.0, state->body_pitch_rate);
  EXPECT_DOUBLE_EQ(0.0, state->wheel_position);
  EXPECT_DOUBLE_EQ(0.0, state->wheel_velocity);
}

TEST(InvertedPendulumStateEstimator, ExtractsPositivePitchFromQuaternion)
{
  constexpr double kPitch = 0.35;
  const auto imu_sample = make_imu_sample_from_pitch(kPitch);

  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    imu_sample, lqr_controller::WheelStateSample{});

  ASSERT_TRUE(state.has_value());
  EXPECT_NEAR(kPitch, state->body_pitch, kTolerance);
}

TEST(InvertedPendulumStateEstimator, NormalizesFiniteNonUnitQuaternion)
{
  constexpr double kPitch = -0.2;
  auto imu_sample = make_imu_sample_from_pitch(kPitch);
  imu_sample.orientation_x *= 3.0;
  imu_sample.orientation_y *= 3.0;
  imu_sample.orientation_z *= 3.0;
  imu_sample.orientation_w *= 3.0;

  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    imu_sample, lqr_controller::WheelStateSample{});

  ASSERT_TRUE(state.has_value());
  EXPECT_NEAR(kPitch, state->body_pitch, kTolerance);
}

TEST(InvertedPendulumStateEstimator, RejectsZeroLengthQuaternion)
{
  lqr_controller::ImuStateSample imu_sample;
  imu_sample.orientation_w = 0.0;

  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    imu_sample, lqr_controller::WheelStateSample{});

  EXPECT_FALSE(state.has_value());
}

TEST(InvertedPendulumStateEstimator, RejectsNonFiniteQuaternion)
{
  const auto expect_missing_state =
    [](const lqr_controller::ImuStateSample & imu_sample) {
      const auto state = lqr_controller::estimate_inverted_pendulum_state(
        imu_sample, lqr_controller::WheelStateSample{});

      EXPECT_FALSE(state.has_value());
    };
  const auto not_a_number = std::numeric_limits<double>::quiet_NaN();

  auto imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.orientation_x = not_a_number;
  expect_missing_state(imu_sample);

  imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.orientation_y = not_a_number;
  expect_missing_state(imu_sample);

  imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.orientation_z = not_a_number;
  expect_missing_state(imu_sample);

  imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.orientation_w = not_a_number;
  expect_missing_state(imu_sample);
}

TEST(InvertedPendulumStateEstimator, RejectsNonFiniteAngularVelocity)
{
  const auto expect_missing_state =
    [](const lqr_controller::ImuStateSample & imu_sample) {
      const auto state = lqr_controller::estimate_inverted_pendulum_state(
        imu_sample, lqr_controller::WheelStateSample{});

      EXPECT_FALSE(state.has_value());
    };
  const auto infinity = std::numeric_limits<double>::infinity();

  auto imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.angular_velocity_x = infinity;
  expect_missing_state(imu_sample);

  imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.angular_velocity_y = infinity;
  expect_missing_state(imu_sample);

  imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.angular_velocity_z = infinity;
  expect_missing_state(imu_sample);
}

TEST(InvertedPendulumStateEstimator, RejectsNonFiniteWheelState)
{
  const auto expect_missing_state =
    [](const lqr_controller::WheelStateSample & wheel_sample) {
      const auto state = lqr_controller::estimate_inverted_pendulum_state(
        lqr_controller::ImuStateSample{}, wheel_sample);

      EXPECT_FALSE(state.has_value());
    };
  const auto not_a_number = std::numeric_limits<double>::quiet_NaN();

  auto wheel_sample = lqr_controller::WheelStateSample{};
  wheel_sample.left_position = not_a_number;
  expect_missing_state(wheel_sample);

  wheel_sample = lqr_controller::WheelStateSample{};
  wheel_sample.left_velocity = not_a_number;
  expect_missing_state(wheel_sample);

  wheel_sample = lqr_controller::WheelStateSample{};
  wheel_sample.right_position = not_a_number;
  expect_missing_state(wheel_sample);

  wheel_sample = lqr_controller::WheelStateSample{};
  wheel_sample.right_velocity = not_a_number;
  expect_missing_state(wheel_sample);
}

TEST(InvertedPendulumStateEstimator, MapsAngularVelocityYToBodyPitchRate)
{
  auto imu_sample = lqr_controller::ImuStateSample{};
  imu_sample.angular_velocity_y = 1.25;

  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    imu_sample, lqr_controller::WheelStateSample{});

  ASSERT_TRUE(state.has_value());
  EXPECT_DOUBLE_EQ(1.25, state->body_pitch_rate);
}

TEST(InvertedPendulumStateEstimator, AveragesLeftAndRightWheelState)
{
  lqr_controller::WheelStateSample wheel_sample;
  wheel_sample.left_position = 1.0;
  wheel_sample.right_position = 3.0;
  wheel_sample.left_velocity = -2.0;
  wheel_sample.right_velocity = 0.5;

  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    lqr_controller::ImuStateSample{}, wheel_sample);

  ASSERT_TRUE(state.has_value());
  EXPECT_DOUBLE_EQ(2.0, state->wheel_position);
  EXPECT_DOUBLE_EQ(-0.75, state->wheel_velocity);
}

TEST(InvertedPendulumStateEstimator, DoesNotWrapWheelPosition)
{
  lqr_controller::WheelStateSample wheel_sample;
  wheel_sample.left_position = 8.0;
  wheel_sample.right_position = 10.0;

  const auto state = lqr_controller::estimate_inverted_pendulum_state(
    lqr_controller::ImuStateSample{}, wheel_sample);

  ASSERT_TRUE(state.has_value());
  EXPECT_DOUBLE_EQ(9.0, state->wheel_position);
}

}  // namespace
