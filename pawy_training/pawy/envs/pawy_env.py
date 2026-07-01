"""Gymnasium MuJoCo environment for Pawy's balancing Policy."""

from __future__ import annotations

import math
from collections import deque
from pathlib import Path
from typing import Any

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from pawy.config import EnvConfig
from pawy.contracts import (
    ACTION_HIGH,
    ACTION_LOW,
    ACTION_NAMES,
    ACTION_SIZE,
    BASE_LINK_HEIGHT_OFFSET_METERS,
    OBSERVATION_SIZE,
    TRACK_WIDTH_METERS,
    WHEEL_RADIUS_METERS,
)
from pawy.curriculum import DEFAULT_CURRICULUM_STAGES, CommandRange
from pawy.rewards import (
    action_rate_penalty,
    balance_reward,
    total_reward,
    velocity_tracking_reward,
    wheel_derived_velocity,
)


class PawyEnv(gym.Env[np.ndarray, np.ndarray]):
    """MuJoCo-backed Pawy environment with frozen Observation and Action contracts."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(
        self,
        *,
        model_path: str | Path,
        config: EnvConfig | None = None,
        command_range: CommandRange | None = None,
        render_mode: str | None = None,
    ) -> None:
        import mujoco

        self.config = config or EnvConfig()
        self.model_path = Path(model_path)
        self.model = mujoco.MjModel.from_xml_path(str(self.model_path))
        self.model.opt.timestep = self.config.control_dt / self.config.frame_skip
        self.data = mujoco.MjData(self.model)
        self.render_mode = render_mode
        self._renderer: Any | None = None
        self._mujoco = mujoco

        self._validate_model_contract()
        self._joint_qpos_addresses = self._joint_addresses("qpos")
        self._joint_qvel_addresses = self._joint_addresses("qvel")
        self._ground_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ground")

        self.action_space = spaces.Box(low=ACTION_LOW, high=ACTION_HIGH, dtype=np.float32)
        self.observation_space = spaces.Box(
            low=-np.inf,
            high=np.inf,
            shape=(OBSERVATION_SIZE,),
            dtype=np.float32,
        )

        self.command_range = command_range or DEFAULT_CURRICULUM_STAGES[0].command_range
        self._velocity_command = (0.0, 0.0)
        self._previous_action = np.zeros(ACTION_SIZE, dtype=np.float32)
        self._delayed_actions: deque[np.ndarray] = deque([self._previous_action.copy()], maxlen=1)
        self._step_count = 0
        self._max_episode_steps = max(
            1, round(self.config.max_episode_seconds / self.config.control_dt)
        )
        self._previous_base_linear_velocity = np.zeros(3, dtype=np.float64)

        self._nominal_body_mass = self.model.body_mass.copy()
        self._nominal_body_ipos = self.model.body_ipos.copy()
        self._nominal_geom_friction = self.model.geom_friction.copy()
        self._nominal_actuator_gainprm = self.model.actuator_gainprm.copy()
        self._nominal_actuator_biasprm = self.model.actuator_biasprm.copy()

    def set_command_range(self, command_range: CommandRange) -> None:
        self.command_range = command_range

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)

        self._restore_domain_parameters()
        if self.config.randomize_domain:
            self._apply_domain_randomization()

        self._mujoco.mj_resetData(self.model, self.data)
        self._reset_pose()
        self._velocity_command = self.command_range.sample(self.np_random)
        self._previous_action = np.zeros(ACTION_SIZE, dtype=np.float32)
        self._reset_action_delay()
        self._step_count = 0
        self._previous_base_linear_velocity = self.data.qvel[:3].copy()
        self._mujoco.mj_forward(self.model, self.data)

        observation = self._observation(linear_acceleration=np.zeros(3, dtype=np.float64))
        return observation, self._info(fell=False)

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        action = np.clip(np.asarray(action, dtype=np.float32), ACTION_LOW, ACTION_HIGH)
        applied_action = self._delayed_action(action)
        self.data.ctrl[:] = applied_action

        previous_base_linear_velocity = self.data.qvel[:3].copy()
        for _ in range(self.config.frame_skip):
            self._mujoco.mj_step(self.model, self.data)
        self._step_count += 1

        linear_acceleration = (
            self.data.qvel[:3] - previous_base_linear_velocity
        ) / self.config.control_dt
        pitch, roll = self._pitch_roll()
        fell = self._fell(pitch=pitch, roll=roll)
        truncated = self._step_count >= self._max_episode_steps
        actual_vx, actual_wz = self._actual_velocity()

        balance = balance_reward(pitch=pitch, roll=roll)
        tracking = velocity_tracking_reward(
            actual_vx,
            actual_wz,
            self._velocity_command[0],
            self._velocity_command[1],
            sigma_vx=self.config.sigma_vx,
            sigma_wz=self.config.sigma_wz,
        )
        action_rate = action_rate_penalty(action, self._previous_action)
        reward = total_reward(
            balance=balance, tracking=tracking, action_rate=action_rate, terminated=fell
        )

        self._previous_action = action.copy()
        observation = self._observation(linear_acceleration=linear_acceleration)
        info = self._info(
            fell=fell,
            balance_reward=balance,
            velocity_tracking_reward=tracking,
            action_rate_penalty=action_rate,
            actual_vx=actual_vx,
            actual_wz=actual_wz,
        )
        return observation, reward, fell, truncated, info

    def render(self) -> np.ndarray:
        if self.render_mode != "rgb_array":
            raise NotImplementedError("PawyEnv only supports render_mode='rgb_array'")
        if self._renderer is None:
            self._renderer = self._mujoco.Renderer(self.model)
        self._renderer.update_scene(self.data)
        return self._renderer.render()

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    def _validate_model_contract(self) -> None:
        if self.model.nu != ACTION_SIZE:
            raise ValueError(
                f"MuJoCo model must expose {ACTION_SIZE} actuators, found {self.model.nu}"
            )
        actuator_names = tuple(
            self._mujoco.mj_id2name(self.model, self._mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
            for actuator_id in range(self.model.nu)
        )
        if actuator_names != ACTION_NAMES:
            raise ValueError(
                f"MuJoCo actuator order mismatch: expected {ACTION_NAMES}, got {actuator_names}"
            )

    def _joint_addresses(self, address_kind: str) -> np.ndarray:
        addresses: list[int] = []
        for joint_name in (
            "left_hip_joint",
            "left_knee_joint",
            "left_wheel_joint",
            "right_hip_joint",
            "right_knee_joint",
            "right_wheel_joint",
        ):
            joint_id = self._mujoco.mj_name2id(
                self.model, self._mujoco.mjtObj.mjOBJ_JOINT, joint_name
            )
            if joint_id < 0:
                raise ValueError(f"MuJoCo model is missing joint: {joint_name}")
            if address_kind == "qpos":
                addresses.append(int(self.model.jnt_qposadr[joint_id]))
            else:
                addresses.append(int(self.model.jnt_dofadr[joint_id]))
        return np.array(addresses, dtype=np.int32)

    def _reset_pose(self) -> None:
        self.data.qpos[:] = 0.0
        self.data.qvel[:] = 0.0
        self.data.qpos[:3] = np.array([0.0, 0.0, 0.0], dtype=np.float64)

        roll = 0.0
        pitch = 0.0
        if self.config.randomize_initial_conditions:
            roll = float(self.np_random.uniform(-0.05, 0.05))
            pitch = float(self.np_random.uniform(-0.05, 0.05))
            self.data.qpos[self._joint_qpos_addresses] = self.np_random.uniform(-0.05, 0.05, size=6)
            self.data.qvel[:] = self.np_random.uniform(-0.05, 0.05, size=self.model.nv)

        self.data.qpos[3:7] = _quat_wxyz_from_roll_pitch_yaw(roll=roll, pitch=pitch, yaw=0.0)

    def _reset_action_delay(self) -> None:
        delay_frames = 0
        if self.config.randomize_domain:
            delay_frames = int(
                self.np_random.integers(
                    self.config.actuator_delay_frames_min,
                    self.config.actuator_delay_frames_max + 1,
                )
            )
        self._delayed_actions = deque(
            [np.zeros(ACTION_SIZE, dtype=np.float32) for _ in range(delay_frames + 1)],
            maxlen=delay_frames + 1,
        )

    def _delayed_action(self, action: np.ndarray) -> np.ndarray:
        self._delayed_actions.append(action.copy())
        return self._delayed_actions[0]

    def _restore_domain_parameters(self) -> None:
        self.model.body_mass[:] = self._nominal_body_mass
        self.model.body_ipos[:] = self._nominal_body_ipos
        self.model.geom_friction[:] = self._nominal_geom_friction
        self.model.actuator_gainprm[:] = self._nominal_actuator_gainprm
        self.model.actuator_biasprm[:] = self._nominal_actuator_biasprm

    def _apply_domain_randomization(self) -> None:
        moving_body_ids = np.where(self._nominal_body_mass > 0.0)[0]
        self.model.body_mass[moving_body_ids] = self._nominal_body_mass[
            moving_body_ids
        ] * self.np_random.uniform(
            0.85,
            1.15,
            size=len(moving_body_ids),
        )
        self.model.body_ipos[moving_body_ids] = self._nominal_body_ipos[
            moving_body_ids
        ] + self.np_random.uniform(
            -0.02,
            0.02,
            size=(len(moving_body_ids), 3),
        )
        self.model.geom_friction[:, 0] = self.np_random.uniform(0.5, 1.2, size=self.model.ngeom)

        for actuator_id in (0, 1, 3, 4):
            kp = float(self.np_random.uniform(18.0, 22.0))
            kv = float(self.np_random.uniform(0.48, 0.52))
            self.model.actuator_gainprm[actuator_id, 0] = kp
            self.model.actuator_biasprm[actuator_id, 1] = -kp
            self.model.actuator_biasprm[actuator_id, 2] = -kv

    def _observation(self, *, linear_acceleration: np.ndarray) -> np.ndarray:
        orientation_xyzw = np.array(
            [self.data.qpos[4], self.data.qpos[5], self.data.qpos[6], self.data.qpos[3]],
            dtype=np.float32,
        )
        angular_velocity = self.data.qvel[3:6].astype(np.float32)
        noisy_linear_acceleration = linear_acceleration.astype(np.float32)
        if self.config.randomize_domain:
            angular_velocity += self.np_random.normal(
                0.0, self.config.gyro_noise_std, size=3
            ).astype(np.float32)

        joint_positions = self.data.qpos[self._joint_qpos_addresses].astype(np.float32)
        if self.config.randomize_domain:
            joint_positions += self.np_random.normal(
                0.0, self.config.encoder_noise_std, size=6
            ).astype(np.float32)
        joint_velocities = self.data.qvel[self._joint_qvel_addresses].astype(np.float32)

        observation = np.concatenate(
            (
                orientation_xyzw,
                angular_velocity,
                noisy_linear_acceleration,
                np.asarray(self._velocity_command, dtype=np.float32),
                self._projected_gravity().astype(np.float32),
                joint_positions,
                joint_velocities,
                self._previous_action.astype(np.float32),
            )
        )
        return observation.astype(np.float32)

    def _projected_gravity(self) -> np.ndarray:
        return _rotate_vector_by_inverse_quat_wxyz(
            np.array([0.0, 0.0, -1.0], dtype=np.float64),
            self.data.qpos[3:7],
        )

    def _pitch_roll(self) -> tuple[float, float]:
        roll, pitch, _yaw = _roll_pitch_yaw_from_quat_wxyz(self.data.qpos[3:7])
        return pitch, roll

    def _base_link_height(self) -> float:
        return float(self.data.qpos[2] + BASE_LINK_HEIGHT_OFFSET_METERS)

    def _actual_velocity(self) -> tuple[float, float]:
        left_wheel_velocity = float(self.data.qvel[self._joint_qvel_addresses[2]])
        right_wheel_velocity = float(self.data.qvel[self._joint_qvel_addresses[5]])
        return wheel_derived_velocity(
            left_wheel_velocity,
            right_wheel_velocity,
            wheel_radius=self.config.wheel_radius or WHEEL_RADIUS_METERS,
            track_width=self.config.track_width or TRACK_WIDTH_METERS,
        )

    def _fell(self, *, pitch: float, roll: float) -> bool:
        angle_limit = math.radians(40.0)
        return (
            abs(pitch) > angle_limit
            or abs(roll) > angle_limit
            or self._base_link_height() < 0.3
            or self._has_non_wheel_ground_contact()
        )

    def _has_non_wheel_ground_contact(self) -> bool:
        if self._ground_geom_id < 0:
            return False
        for contact_id in range(self.data.ncon):
            contact = self.data.contact[contact_id]
            if contact.geom1 == self._ground_geom_id:
                other_geom_id = contact.geom2
            elif contact.geom2 == self._ground_geom_id:
                other_geom_id = contact.geom1
            else:
                continue
            body_id = int(self.model.geom_bodyid[other_geom_id])
            body_name = (
                self._mujoco.mj_id2name(self.model, self._mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
            )
            if not body_name.endswith("_wheel_link"):
                return True
        return False

    def _info(self, *, fell: bool, **reward_terms: float) -> dict[str, Any]:
        return {
            "fell": fell,
            "velocity_command": self._velocity_command,
            "curriculum_command_range": self.command_range,
            **reward_terms,
        }


def _quat_wxyz_from_roll_pitch_yaw(*, roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ],
        dtype=np.float64,
    )


def _roll_pitch_yaw_from_quat_wxyz(quat: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = quat
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _rotate_vector_by_inverse_quat_wxyz(vector: np.ndarray, quat: np.ndarray) -> np.ndarray:
    w, x, y, z = quat
    rotation = np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    return rotation.T @ vector
