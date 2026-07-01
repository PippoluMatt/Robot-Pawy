import numpy as np

from pawy.contracts import (
    ACTION_HIGH,
    ACTION_LOW,
    ACTION_NAMES,
    ACTION_SCALE,
    ACTION_SIZE,
    JOINT_ORDER,
    OBSERVATION_SIZE,
    OBSERVATION_SLICES,
)


def test_observation_and_action_contracts_are_frozen() -> None:
    assert OBSERVATION_SIZE == 33
    assert ACTION_SIZE == 6
    assert JOINT_ORDER == (
        "left_hip",
        "left_knee",
        "left_wheel",
        "right_hip",
        "right_knee",
        "right_wheel",
    )
    assert ACTION_NAMES == (
        "left_hip_position_target",
        "left_knee_position_target",
        "left_wheel_velocity_target",
        "right_hip_position_target",
        "right_knee_position_target",
        "right_wheel_velocity_target",
    )

    assert OBSERVATION_SLICES["imu_orientation_quat_xyzw"] == slice(0, 4)
    assert OBSERVATION_SLICES["previous_action"] == slice(27, 33)
    np.testing.assert_allclose(ACTION_LOW, [-1.5708, -1.5708, -50.0, -1.5708, -1.5708, -50.0])
    np.testing.assert_allclose(ACTION_HIGH, [1.5708, 1.5708, 50.0, 1.5708, 1.5708, 50.0])
    np.testing.assert_allclose(ACTION_SCALE, [1.5708, 1.5708, 50.0, 1.5708, 1.5708, 50.0])
