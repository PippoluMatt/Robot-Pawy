"""Reward terms for Pawy's training environment."""

from __future__ import annotations

import math

import numpy as np

from pawy.contracts import ACTION_SCALE


def wheel_derived_velocity(
    left_wheel_velocity: float,
    right_wheel_velocity: float,
    *,
    wheel_radius: float,
    track_width: float,
) -> tuple[float, float]:
    """Return forward speed and yaw rate from wheel angular velocities."""
    vx = wheel_radius * (left_wheel_velocity + right_wheel_velocity) / 2.0
    wz = wheel_radius * (right_wheel_velocity - left_wheel_velocity) / track_width
    return vx, wz


def balance_reward(*, pitch: float, roll: float) -> float:
    """Reward upright posture in pitch and roll."""
    return 1.0 + 0.5 * (math.cos(pitch) + math.cos(roll))


def velocity_tracking_reward(
    actual_vx: float,
    actual_wz: float,
    command_vx: float,
    command_wz: float,
    *,
    sigma_vx: float,
    sigma_wz: float,
) -> float:
    """Reward matching the Velocity Command with separate component scales."""
    vx_term = ((actual_vx - command_vx) / sigma_vx) ** 2
    wz_term = ((actual_wz - command_wz) / sigma_wz) ** 2
    return math.exp(-(vx_term + wz_term))


def action_rate_penalty(
    action: np.ndarray,
    previous_action: np.ndarray,
    *,
    action_scale: np.ndarray = ACTION_SCALE,
) -> float:
    """Penalize Action changes after normalizing each dimension by physical scale."""
    normalized_delta = (np.asarray(action) - np.asarray(previous_action)) / action_scale
    return -float(np.mean(np.square(normalized_delta)))


def total_reward(
    *,
    balance: float,
    tracking: float,
    action_rate: float,
    terminated: bool,
    balance_weight: float = 0.8,
    tracking_weight: float = 0.65,
    action_rate_weight: float = 0.001,
    termination_penalty: float = -100.0,
) -> float:
    reward = (
        balance_weight * balance + tracking_weight * tracking + action_rate_weight * action_rate
    )
    if terminated:
        reward += termination_penalty
    return reward
