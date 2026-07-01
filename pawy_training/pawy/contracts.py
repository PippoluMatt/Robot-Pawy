"""Deployment contracts shared by training and ONNX inference."""

from __future__ import annotations

import numpy as np

OBSERVATION_SIZE = 33
ACTION_SIZE = 6

JOINT_ORDER = (
    "left_hip",
    "left_knee",
    "left_wheel",
    "right_hip",
    "right_knee",
    "right_wheel",
)

ACTION_NAMES = (
    "left_hip_position_target",
    "left_knee_position_target",
    "left_wheel_velocity_target",
    "right_hip_position_target",
    "right_knee_position_target",
    "right_wheel_velocity_target",
)

ACTION_LOW = np.array([-1.5708, -1.5708, -50.0, -1.5708, -1.5708, -50.0], dtype=np.float32)
ACTION_HIGH = np.array([1.5708, 1.5708, 50.0, 1.5708, 1.5708, 50.0], dtype=np.float32)
ACTION_SCALE = np.maximum(np.abs(ACTION_LOW), np.abs(ACTION_HIGH)).astype(np.float32)

OBSERVATION_SLICES = {
    "imu_orientation_quat_xyzw": slice(0, 4),
    "imu_angular_velocity_xyz": slice(4, 7),
    "imu_linear_acceleration_xyz": slice(7, 10),
    "velocity_command_vx_wz": slice(10, 12),
    "projected_gravity_xyz": slice(12, 15),
    "joint_positions": slice(15, 21),
    "joint_velocities": slice(21, 27),
    "previous_action": slice(27, 33),
}

WHEEL_RADIUS_METERS = 0.13
TRACK_WIDTH_METERS = 0.5
BASE_LINK_HEIGHT_OFFSET_METERS = 0.6264
