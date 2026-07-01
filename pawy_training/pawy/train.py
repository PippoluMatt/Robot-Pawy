"""Training orchestration for Pawy's PPO Policy."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import torch as th
from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecNormalize

from pawy.callbacks import CurriculumCallback
from pawy.config import PawyConfig
from pawy.curriculum import Curriculum
from pawy.envs import PawyEnv
from pawy.export import export_policy_to_onnx, validate_onnx_output_shape
from pawy.model import build_mujoco_model
from pawy.policies import SharedTrunkExtractor


@dataclass(frozen=True)
class TrainingResult:
    model_path: Path
    policy_path: Path
    vecnormalize_path: Path
    onnx_path: Path | None


def train_policy(config: PawyConfig) -> TrainingResult:
    model_path = _resolve_model_path(config)
    curriculum = Curriculum()
    vec_env = _make_vec_env(config=config, model_path=model_path, curriculum=curriculum)
    vec_normalize = VecNormalize(
        vec_env,
        training=True,
        norm_obs=config.training.normalize_observations,
        norm_reward=config.training.normalize_rewards,
        gamma=config.ppo.gamma,
    )

    policy_kwargs = {
        "features_extractor_class": SharedTrunkExtractor,
        "features_extractor_kwargs": {"features_dim": 256},
        "net_arch": [],
        "activation_fn": th.nn.Tanh,
    }
    model = PPO(
        "MlpPolicy",
        vec_normalize,
        learning_rate=config.ppo.learning_rate,
        n_steps=config.ppo.n_steps,
        batch_size=config.ppo.batch_size,
        n_epochs=config.ppo.n_epochs,
        gamma=config.ppo.gamma,
        gae_lambda=config.ppo.gae_lambda,
        clip_range=config.ppo.clip_range,
        ent_coef=config.ppo.ent_coef,
        vf_coef=config.ppo.vf_coef,
        max_grad_norm=config.ppo.max_grad_norm,
        target_kl=config.ppo.target_kl,
        policy_kwargs=policy_kwargs,
        tensorboard_log=str(config.training.log_dir)
        if config.training.log_dir is not None
        else None,
        seed=config.training.seed,
        verbose=1,
    )

    callback = CurriculumCallback(curriculum=curriculum, verbose=1)
    model.learn(total_timesteps=config.training.total_timesteps, callback=callback)

    config.training.save_path.parent.mkdir(parents=True, exist_ok=True)
    model.save(str(config.training.save_path))
    vecnormalize_path = config.training.save_path.with_suffix(".vecnormalize.pkl")
    vec_normalize.save(str(vecnormalize_path))

    onnx_path = None
    if config.export.path is not None:
        onnx_path = export_policy_to_onnx(
            model,
            output_path=config.export.path,
            vec_normalize=vec_normalize,
            opset_version=config.export.opset_version,
        )
        validate_onnx_output_shape(onnx_path)

    vec_normalize.close()
    return TrainingResult(
        model_path=model_path,
        policy_path=config.training.save_path,
        vecnormalize_path=vecnormalize_path,
        onnx_path=onnx_path,
    )


def _resolve_model_path(config: PawyConfig) -> Path:
    if config.env.model_path is not None:
        return config.env.model_path
    return build_mujoco_model(
        xacro_path=config.model.xacro_path,
        output_path=config.model.output_path,
        description_root=config.model.description_root,
    )


def _make_vec_env(
    *, config: PawyConfig, model_path: Path, curriculum: Curriculum
) -> DummyVecEnv | SubprocVecEnv:
    env_fns = [
        _make_env_fn(
            config=config,
            model_path=model_path,
            command_range=curriculum.current_stage.command_range,
            seed=config.training.seed + index,
        )
        for index in range(config.ppo.num_envs)
    ]
    if config.ppo.num_envs == 1:
        return DummyVecEnv(env_fns)
    return SubprocVecEnv(env_fns)


def _make_env_fn(*, config: PawyConfig, model_path: Path, command_range: object, seed: int):
    def _init() -> Monitor:
        env = PawyEnv(model_path=model_path, config=config.env, command_range=command_range)
        env.reset(seed=seed)
        return Monitor(env)

    return _init
