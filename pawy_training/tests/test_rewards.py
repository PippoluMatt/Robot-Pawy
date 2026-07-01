import math

import numpy as np
import pytest

from pawy.contracts import ACTION_SCALE
from pawy.rewards import (
    action_rate_penalty,
    balance_reward,
    total_reward,
    velocity_tracking_reward,
    wheel_derived_velocity,
)


def test_wheel_derived_velocity_uses_track_width_for_yaw_rate() -> None:
    vx, wz = wheel_derived_velocity(
        left_wheel_velocity=1.0,
        right_wheel_velocity=-1.0,
        wheel_radius=0.13,
        track_width=0.5,
    )

    assert vx == pytest.approx(0.0)
    assert wz == pytest.approx(-0.52)


def test_balance_reward_uses_pitch_and_roll() -> None:
    assert balance_reward(pitch=0.0, roll=0.0) == pytest.approx(2.0)
    assert balance_reward(pitch=math.pi / 2, roll=0.0) == pytest.approx(1.5)
    assert balance_reward(pitch=0.0, roll=math.pi / 2) == pytest.approx(1.5)


def test_velocity_tracking_reward_scales_components_separately() -> None:
    assert velocity_tracking_reward(
        0.0, 0.0, 0.0, 0.0, sigma_vx=0.5, sigma_wz=2.0
    ) == pytest.approx(1.0)
    assert velocity_tracking_reward(
        0.5, 0.0, 0.0, 0.0, sigma_vx=0.5, sigma_wz=2.0
    ) == pytest.approx(math.exp(-1.0))
    assert velocity_tracking_reward(
        0.0, 2.0, 0.0, 0.0, sigma_vx=0.5, sigma_wz=2.0
    ) == pytest.approx(math.exp(-1.0))


def test_action_rate_penalty_is_normalized_by_action_scale() -> None:
    previous_action = np.zeros(6, dtype=np.float32)
    action = np.array([ACTION_SCALE[0], 0.0, ACTION_SCALE[2], 0.0, 0.0, 0.0], dtype=np.float32)

    assert action_rate_penalty(action, previous_action) == pytest.approx(-2.0 / 6.0)


def test_total_reward_applies_weights_and_termination_penalty() -> None:
    assert total_reward(
        balance=2.0, tracking=1.0, action_rate=-0.5, terminated=True
    ) == pytest.approx(0.8 * 2.0 + 0.65 * 1.0 + 0.001 * -0.5 - 100.0)
