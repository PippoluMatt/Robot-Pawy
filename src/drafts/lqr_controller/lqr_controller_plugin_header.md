# LQR Controller Plugin Header Draft

## Task

Create the C++ header for a `ros2_control` LQR controller plugin for Pawy, a bipedal wheeled robot modeled around an inverted pendulum linearization.

## Assumptions

- This task is Stage 1, so the production `.hpp` file is not created yet.
- The controller must be a `ros2_control` plugin.
- The controller class must inherit from `controller_interface::ControllerInterface`.
- The controller must override the required `controller_interface` methods and the lifecycle callbacks needed to configure, activate, deactivate, clean up, and fail safely.
- The LQR controls sagittal-plane balance only. Both wheel joints receive the same velocity command.
- The controller reads raw IMU and wheel state interfaces, then delegates state construction to `estimate_inverted_pendulum_state()`.
- The production implementation should use the existing wheel command interfaces, which are velocity interfaces in `pawy_description/urdf/bipedal_wheeled.ros2_control.xacro`.

## Package

- Package name: `lqr_controller`
- Build type: `ament-cmake`
- Rationale: the requested output is a C++ `.hpp` file for a ROS2 Jazzy `ros2_control` controller plugin.

Expected production header path:

```text
lqr_controller/include/lqr_controller/lqr_controller.hpp
```

Related production files:

```text
lqr_controller/include/lqr_controller/inverted_pendulum_state_estimator.hpp
lqr_controller/src/lqr_controller.cpp
lqr_controller/lqr_controller_plugin.xml
```

## What The Code Will Do

`lqr_controller.hpp` will declare the controller plugin:

- Store a fixed-size gain matrix for the inverted pendulum state.
- Claim the left and right wheel velocity command interfaces.
- Claim the IMU and wheel state interfaces needed to build the inverted pendulum state.
- Read configuration during the lifecycle configure step.
- Validate command and state interfaces during activation.
- Read raw IMU and wheel samples during `update()`.
- Use `estimate_inverted_pendulum_state()` to compute the inverted pendulum state.
- Compute state error against a configurable reference state.
- Apply the LQR control law.
- Clamp the resulting wheel velocity command to configured limits.
- Write equal left and right wheel velocity commands for balance.
- Write zero wheel velocity on invalid state, deactivation, cleanup, shutdown, or error.
- Avoid allocation and parameter reads inside `update()`.

## Key Types And Signatures

Namespace:

```cpp
namespace lqr_controller
```

Command struct:

```cpp
struct WheelVelocityCommand
{
  double left_wheel_velocity;
  double right_wheel_velocity;
};
```

Configuration struct:

```cpp
struct LqrConfig
{
  Eigen::Matrix<double, 1, 4> gain;
  InvertedPendulumState reference_state;
  double max_wheel_velocity;
};
```

Controller class:

```cpp
class LqrController : public controller_interface::ControllerInterface
{
public:
  using SharedPtr = std::shared_ptr<LqrController>;
  using ConstSharedPtr = std::shared_ptr<const LqrController>;

  LqrController();

  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration()
    const override;

  controller_interface::InterfaceConfiguration state_interface_configuration()
    const override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  std::optional<WheelVelocityCommand> compute_command(
    const InvertedPendulumState & state) const;

  std::optional<InvertedPendulumState> read_state() const;
  bool load_parameters();
  bool config_is_valid() const;
  void halt();

  LqrConfig config_;
  std::array<std::string, 2> wheel_joint_names_;
  std::string imu_sensor_name_;
};
```

Expected pseudocode for `compute_command()`:

```text
if state is not finite:
  return no command

if config is not finite or max_wheel_velocity < 0:
  return no command

state_error = state - reference_state
raw_wheel_velocity = -(gain * state_error)
clamped_wheel_velocity = clamp(
  raw_wheel_velocity,
  -max_wheel_velocity,
  max_wheel_velocity)

return WheelVelocityCommand{
  left_wheel_velocity = clamped_wheel_velocity,
  right_wheel_velocity = clamped_wheel_velocity
}
```

Expected pseudocode for lifecycle and update behavior:

```text
on_init:
  declare parameters for wheel joints, IMU sensor, gain, reference state, and max wheel velocity
  return success if declarations succeed

command_interface_configuration:
  return INDIVIDUAL interfaces:
    left_wheel_joint/velocity
    right_wheel_joint/velocity

state_interface_configuration:
  return INDIVIDUAL interfaces needed for:
    imu_sensor/orientation.x
    imu_sensor/orientation.y
    imu_sensor/orientation.z
    imu_sensor/orientation.w
    imu_sensor/angular_velocity.x
    imu_sensor/angular_velocity.y
    imu_sensor/angular_velocity.z
    left_wheel_joint/position
    left_wheel_joint/velocity
    right_wheel_joint/position
    right_wheel_joint/velocity

on_configure:
  read parameters into config_
  validate finite gains, finite reference state, and non-negative max wheel velocity
  return success or error

on_activate:
  verify command and state interfaces are present
  halt wheel commands before first update
  return success or error

update:
  state = read_state()
  if state is missing:
    halt
    return ERROR
  command = compute_command(state.value())
  if command is missing:
    halt
    return ERROR
  write command to left and right wheel velocity command interfaces
  return OK

on_deactivate, on_cleanup, on_shutdown, on_error:
  halt wheel commands when command interfaces are available
  release/reset non-interface controller state where appropriate
  return success
```

## ROS2 Interface

This controller is loaded by `controller_manager` as a `pluginlib` plugin. It does not own direct ROS2 topics, services, or actions in the header.

Plugin base class:

```text
controller_interface::ControllerInterface
```

Plugin class:

```text
lqr_controller::LqrController
```

Plugin export macro location:

```text
lqr_controller/src/lqr_controller.cpp
```

The `.cpp` file should export the plugin with:

```cpp
PLUGINLIB_EXPORT_CLASS(
  lqr_controller::LqrController,
  controller_interface::ControllerInterface)
```

Claimed command interfaces:

- `left_wheel_joint/velocity`
- `right_wheel_joint/velocity`

Claimed state interfaces:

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

## Dependencies

Production package dependencies:

- `ament_cmake`
- `controller_interface`
- `Eigen3`
- `hardware_interface`
- `pluginlib`
- `rclcpp`
- `rclcpp_lifecycle`

Production test dependencies:

- `ament_cmake_gtest`
- `ament_lint_auto`
- `ament_lint_common`

## Configuration Parameters

The controller should declare and read these parameters:

- `wheel_joints`: ordered string array, default `["left_wheel_joint", "right_wheel_joint"]`.
- `imu_sensor_name`: string, default `"imu_sensor"`.
- `gain.body_pitch`: LQR gain for body pitch angle.
- `gain.body_pitch_rate`: LQR gain for body pitch angular velocity.
- `gain.wheel_position`: LQR gain for wheel position.
- `gain.wheel_velocity`: LQR gain for wheel velocity.
- `reference_state.body_pitch`: equilibrium pitch angle in radians.
- `reference_state.body_pitch_rate`: equilibrium pitch rate in radians per second.
- `reference_state.wheel_position`: equilibrium wheel position in radians.
- `reference_state.wheel_velocity`: equilibrium wheel velocity in radians per second.
- `max_wheel_velocity`: wheel command clamp in radians per second.

## Verification For Stage 2

When approved for production, verify with focused unit tests:

- The class derives from `controller_interface::ControllerInterface`.
- The command interface configuration returns the two wheel velocity command interfaces.
- The state interface configuration returns the IMU and wheel state interfaces.
- `on_configure()` accepts valid parameters and rejects non-finite values.
- `on_activate()` fails if required interfaces are missing.
- A zero error state returns zero left and right wheel velocity.
- A nonzero pitch error applies `u = -Kx`.
- Positive and negative commands clamp to `max_wheel_velocity`.
- Non-finite state values return no command.
- Invalid state in `update()` writes zero wheel velocity and returns `ERROR`.
- `on_deactivate()` writes zero wheel velocity.
- Left and right wheel commands are equal for the balance-only controller.
- The plugin is exported and loadable by `pluginlib`.

## Open Questions

- Should the controller command wheel velocity, matching the current URDF control interfaces, or should the robot description change to expose wheel effort for a more standard inverted-pendulum LQR input?
- What is the approved state ordering and sign convention for positive body pitch?
- Should hip and knee joints remain fixed in the rest pose while this controller runs, or should they become part of a larger state vector later?
- Should Stage 2 create only this header, or also create the full minimal plugin files: `package.xml`, `CMakeLists.txt`, `src/lqr_controller.cpp`, `lqr_controller_plugin.xml`, and unit tests?
