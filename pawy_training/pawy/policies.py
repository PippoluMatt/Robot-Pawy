"""SB3 policy components for Pawy."""

from __future__ import annotations

import numpy as np
import torch as th
from gymnasium import spaces
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor


class SharedTrunkExtractor(BaseFeaturesExtractor):
    """Two-layer Tanh trunk shared by the actor and critic heads."""

    def __init__(self, observation_space: spaces.Box, features_dim: int = 256) -> None:
        super().__init__(observation_space, features_dim)
        input_dim = int(np.prod(observation_space.shape))
        self.trunk = th.nn.Sequential(
            th.nn.Flatten(),
            th.nn.Linear(input_dim, 256),
            th.nn.Tanh(),
            th.nn.Linear(256, features_dim),
            th.nn.Tanh(),
        )

    def forward(self, observations: th.Tensor) -> th.Tensor:
        return self.trunk(observations)
