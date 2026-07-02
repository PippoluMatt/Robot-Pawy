# Inverted Pendulum State Estimator Header Draft

## Task

Create a C++ helper header that computes Pawy's inverted pendulum state from raw IMU and wheel state values for the LQR controller.

## Assumptions

- This task is Stage 1, so the production `.hpp` file is not created yet.
- The helper exists because the IMU `ros2_control` state interfaces do not provide body pitch or body pitch rate directly.
- The helper should use `tf2` to convert the IMU orientation quaternion to roll, pitch, and yaw.
- The helper should not inherit from `controller_interface::ControllerInterface`.
- The helper should not read ROS2 parameters, claim hardware interfaces, publish topics, or call lifecycle methods.
- The helper API is a stateless free function, not a class.
- The helper is header-only; public and internal helper functions defined in the header should be `inline`.
- The estimator function should be `noexcept`; invalid input returns `std::nullopt` instead of throwing.
- Internal helper functions live in `namespace lqr_controller::detail`; the header should not use an anonymous namespace.
- `body_pitch` is exactly the pitch returned by `tf2::Matrix3x3(quaternion).getRPY(...)` from the normalized IMU quaternion, with no sign inversion.
- Quaternion handling normalizes any finite nonzero quaternion and rejects only near-zero or non-finite quaternions.
- The first state vector represents the inverted pendulum balance state:
  1. body pitch angle, radians
  2. body pitch angular velocity, radians per second
  3. wheel position, radians
  4. wheel velocity, radians per second
- The first pitch-rate implementation maps IMU `angular_velocity.y` directly to body pitch rate under the sagittal-plane balance assumption: the IMU frame is fixed to `base_link`, roll is small, and roll/yaw coupling is ignored.
- The estimator intentionally does not consume IMU linear acceleration because the IMU is not mounted at the robot center of mass. Acceleration-based tilt, velocity, or center-of-mass compensation requires a later design with the IMU-to-center-of-mass offset.
- Wheel position inputs are encoder-derived unwrapped accumulated joint angles in radians. If a physical encoder reports modulo counts, the hardware interface unwraps them before exposing wheel joint position state.

## Package

- Package name: `lqr_controller`
- Build type: `ament-cmake`
- Rationale: this header supports the C++ `ros2_control` LQR controller plugin while staying independently testable.

Expected production header path:

```text
lqr_controller/include/lqr_controller/inverted_pendulum_state_estimator.hpp
```

Related production file:

```text
lqr_controller/include/lqr_controller/lqr_controller.hpp
```

## What The Code Will Do

`inverted_pendulum_state_estimator.hpp` will declare a small helper API:

- Accept raw IMU orientation quaternion values.
- Accept raw IMU angular velocity values.
- Accept left and right wheel position and velocity values.
- Use `tf2` to convert the IMU quaternion to roll, pitch, and yaw.
- Extract body pitch for the inverted pendulum state.
- Extract or derive body pitch rate from IMU angular velocity.
- Average the left and right wheel states into one sagittal-plane wheel position and velocity.
- Leave encoder unwrapping and wheel-position reference subtraction outside this helper.
- Reject non-finite samples and invalid quaternions.
- Validate every field in `ImuStateSample` and `WheelStateSample` as finite, including angular velocity axes not directly consumed by the first pitch-rate implementation.

## Key Types And Signatures

Namespace:

```cpp
namespace lqr_controller
```

Constants:

```cpp
constexpr double kMinimumQuaternionNormSquared = 1e-24;
```

State struct:

```cpp
struct InvertedPendulumState
{
  double body_pitch = 0.0;
  double body_pitch_rate = 0.0;
  double wheel_position = 0.0;
  double wheel_velocity = 0.0;
};
```

IMU sample struct:

```cpp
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
```

Wheel state sample struct:

```cpp
struct WheelStateSample
{
  double left_position = 0.0;
  double left_velocity = 0.0;
  double right_position = 0.0;
  double right_velocity = 0.0;
};
```

State estimator function:

```cpp
inline std::optional<InvertedPendulumState> estimate_inverted_pendulum_state(
  const ImuStateSample & imu_sample,
  const WheelStateSample & wheel_sample) noexcept;
```

Implementation may use `lqr_controller::detail` helper functions for pitch extraction, pitch-rate extraction, and sample validation. Those helpers should also be `inline` and are not part of the public API.

Expected pseudocode for `estimate_inverted_pendulum_state()`:

```text
if any IMU sample field or wheel sample field is not finite:
  return no state

pitch = compute_pitch(imu_sample)
if pitch is missing:
  return no state

pitch_rate = compute_pitch_rate(imu_sample)
if pitch_rate is missing:
  return no state

wheel_position = 0.5 * (left_wheel_position + right_wheel_position)
wheel_velocity = 0.5 * (left_wheel_velocity + right_wheel_velocity)

return InvertedPendulumState{
  body_pitch = pitch,
  body_pitch_rate = pitch_rate,
  wheel_position = wheel_position,
  wheel_velocity = wheel_velocity
}
```

Expected pseudocode for `compute_pitch()`:

```text
quaternion = tf2::Quaternion(
  orientation_x,
  orientation_y,
  orientation_z,
  orientation_w)

if quaternion length squared is less than kMinimumQuaternionNormSquared:
  return no pitch

normalize quaternion
tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw)
return pitch
```

The returned pitch is used directly as `body_pitch`; the helper does not invert its sign.

Expected first implementation for `compute_pitch_rate()`:

```text
return imu_sample.angular_velocity_y
```

This assumes the IMU frame is aligned with the body frame, the body pitch axis is positive Y, and the controller is operating near the sagittal plane so `angular_velocity.y` is an acceptable first body pitch-rate estimate. It intentionally ignores roll/yaw coupling.

## ROS2 Interface

This helper has no direct ROS2 topics, services, actions, lifecycle callbacks, or claimed hardware interfaces.

It consumes values that the controller plugin reads from these state interfaces:

- `imu_sensor/orientation.x`
- `imu_sensor/orientation.y`
- `imu_sensor/orientation.z`
- `imu_sensor/orientation.w`
- `imu_sensor/angular_velocity.x`
- `imu_sensor/angular_velocity.y`
- `imu_sensor/angular_velocity.z`
- `left_wheel_joint/position`
- `left_wheel_joint/velocity`
- `right_wheel_joint/position`
- `right_wheel_joint/velocity`

The helper intentionally ignores `imu_sensor/linear_acceleration.*` interfaces, even if they are exposed by the robot description, because this draft does not model the IMU offset from the robot center of mass.

## Dependencies

Production package dependencies:

- `ament_cmake`
- `tf2`

Production test dependencies:

- `ament_cmake_gtest`
- `ament_lint_auto`
- `ament_lint_common`

## Configuration Parameters

No ROS2 parameters belong in this helper header.

The controller may later expose parameters for frame assumptions or sign conventions if the IMU frame is not fixed relative to the controller frame.

Wheel-position reference handling belongs in the controller state-error calculation, not in this estimator. The estimator returns raw averaged unwrapped wheel position.

## Verification For Stage 2

When approved for production, verify with focused unit tests:

- A known quaternion converts to the expected body pitch.
- A known positive-Y rotation quaternion returns positive `body_pitch`.
- A finite non-unit quaternion is normalized before pitch extraction.
- Default-constructed `ImuStateSample{}` and `WheelStateSample{}` produce a zero state.
- A zero-length quaternion returns no state.
- Non-finite quaternion values return no state.
- Non-finite angular velocity values return no state.
- Non-finite wheel state values return no state.
- IMU angular velocity Y maps to body pitch rate under the approved frame assumption.
- Left and right wheel positions are averaged into `wheel_position`.
- Left and right wheel velocities are averaged into `wheel_velocity`.
- Wheel position is not wrapped to `[-pi, pi]`.

## Open Questions

- None for this helper after review. Future acceleration-based center-of-mass estimation remains out of scope for this draft.
