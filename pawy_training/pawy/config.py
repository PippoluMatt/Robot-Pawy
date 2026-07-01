"""Configuration loading for the Pawy training pipeline."""

from __future__ import annotations

from dataclasses import dataclass, field, fields, is_dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass
class ModelBuildConfig:
    xacro_path: Path | None = None
    output_path: Path = Path("build/pawy_mujoco.xml")
    description_root: Path | None = None


@dataclass
class EnvConfig:
    model_path: Path | None = None
    max_episode_seconds: float = 12.0
    control_dt: float = 0.02
    frame_skip: int = 10
    sigma_vx: float = 0.33
    sigma_wz: float = 0.75
    wheel_radius: float = 0.13
    track_width: float = 0.5
    randomize_initial_conditions: bool = True
    randomize_domain: bool = True
    actuator_delay_frames_min: int = 0
    actuator_delay_frames_max: int = 2
    gyro_noise_std: float = 0.005
    encoder_noise_std: float = 0.001


@dataclass
class PPOConfig:
    learning_rate: float = 3e-4
    n_steps: int = 2048
    batch_size: int = 256
    n_epochs: int = 10
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_range: float = 0.2
    ent_coef: float = 0.0
    vf_coef: float = 0.5
    max_grad_norm: float = 0.5
    target_kl: float | None = None
    num_envs: int = 8


@dataclass
class TrainingConfig:
    total_timesteps: int = 1_000_000
    seed: int = 1
    log_dir: Path | None = None
    save_path: Path = Path("build/pawy_ppo.zip")
    normalize_observations: bool = True
    normalize_rewards: bool = False


@dataclass
class ExportConfig:
    path: Path | None = None
    opset_version: int = 17


@dataclass
class PawyConfig:
    model: ModelBuildConfig = field(default_factory=ModelBuildConfig)
    env: EnvConfig = field(default_factory=EnvConfig)
    ppo: PPOConfig = field(default_factory=PPOConfig)
    training: TrainingConfig = field(default_factory=TrainingConfig)
    export: ExportConfig = field(default_factory=ExportConfig)


PATH_FIELDS = {
    "xacro_path",
    "output_path",
    "description_root",
    "model_path",
    "log_dir",
    "save_path",
    "path",
}


def load_config(path: str | Path | None) -> PawyConfig:
    config = PawyConfig()
    if path is None:
        return config

    config_path = Path(path)
    data = yaml.safe_load(config_path.read_text()) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Config file must contain a YAML mapping: {config_path}")

    _apply_overrides(config, data)
    return config


def _apply_overrides(target: Any, overrides: dict[str, Any]) -> None:
    valid_fields = {field.name for field in fields(target)}
    for key, value in overrides.items():
        if key not in valid_fields:
            raise ValueError(f"Unknown config key: {key}")

        current_value = getattr(target, key)
        if is_dataclass(current_value):
            if not isinstance(value, dict):
                raise ValueError(f"Config key {key} must be a mapping")
            _apply_overrides(current_value, value)
            continue

        if key in PATH_FIELDS and value is not None:
            value = Path(value)
        setattr(target, key, value)
