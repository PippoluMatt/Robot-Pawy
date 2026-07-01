"""ONNX export for trained Pawy policies."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import torch as th

from pawy.contracts import ACTION_HIGH, ACTION_LOW, ACTION_SIZE, OBSERVATION_SIZE


class NormalizedPolicyModule(th.nn.Module):
    """Wrap an SB3 policy with frozen VecNormalize observation statistics."""

    def __init__(
        self,
        policy: th.nn.Module,
        *,
        obs_mean: np.ndarray,
        obs_var: np.ndarray,
        epsilon: float,
        clip_obs: float,
    ) -> None:
        super().__init__()
        self.policy = policy
        self.register_buffer("obs_mean", th.as_tensor(obs_mean, dtype=th.float32))
        self.register_buffer("obs_std", th.sqrt(th.as_tensor(obs_var, dtype=th.float32) + epsilon))
        self.register_buffer("action_low", th.as_tensor(ACTION_LOW, dtype=th.float32))
        self.register_buffer("action_high", th.as_tensor(ACTION_HIGH, dtype=th.float32))
        self.clip_obs = float(clip_obs)

    def forward(self, observations: th.Tensor) -> th.Tensor:
        normalized_observations = th.clamp(
            (observations - self.obs_mean) / self.obs_std,
            -self.clip_obs,
            self.clip_obs,
        )
        features = self.policy.extract_features(normalized_observations)
        if isinstance(features, tuple):
            latent_pi = self.policy.mlp_extractor.forward_actor(features[0])
        else:
            latent_pi = self.policy.mlp_extractor.forward_actor(features)
        mean_actions = self.policy.action_net(latent_pi)
        return th.clamp(mean_actions, self.action_low, self.action_high)


def export_policy_to_onnx(
    model: object,
    *,
    output_path: str | Path,
    vec_normalize: object | None,
    opset_version: int = 17,
) -> Path:
    """Export a deterministic Policy to ONNX with observation normalization baked in."""
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    if vec_normalize is None:
        obs_mean = np.zeros(OBSERVATION_SIZE, dtype=np.float32)
        obs_var = np.ones(OBSERVATION_SIZE, dtype=np.float32)
        epsilon = 1e-8
        clip_obs = 10.0
    else:
        obs_mean = vec_normalize.obs_rms.mean.astype(np.float32)
        obs_var = vec_normalize.obs_rms.var.astype(np.float32)
        epsilon = float(vec_normalize.epsilon)
        clip_obs = float(vec_normalize.clip_obs)

    export_device = th.device("cpu")
    policy = model.policy.to(export_device)
    module = NormalizedPolicyModule(
        policy,
        obs_mean=obs_mean,
        obs_var=obs_var,
        epsilon=epsilon,
        clip_obs=clip_obs,
    ).to(export_device)
    module.eval()

    dummy_observation = th.zeros((1, OBSERVATION_SIZE), dtype=th.float32, device=export_device)
    th.onnx.export(
        module,
        dummy_observation,
        str(output_path),
        input_names=["observation"],
        output_names=["action"],
        dynamic_axes={"observation": {0: "batch"}, "action": {0: "batch"}},
        opset_version=opset_version,
        dynamo=False,
    )

    return output_path


def validate_onnx_output_shape(output_path: str | Path) -> None:
    import onnx

    onnx_model = onnx.load(str(output_path))
    output = onnx_model.graph.output[0]
    last_dim = output.type.tensor_type.shape.dim[-1].dim_value
    if last_dim != ACTION_SIZE:
        raise ValueError(f"ONNX action output must have size {ACTION_SIZE}, found {last_dim}")
