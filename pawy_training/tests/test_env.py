import shutil
from pathlib import Path

import numpy as np
import pytest

from pawy.config import EnvConfig
from pawy.contracts import ACTION_SIZE, OBSERVATION_SIZE
from pawy.envs import PawyEnv
from pawy.model import build_mujoco_model
from tests.test_model_builder import MINIMAL_URDF


def test_env_reset_and_step_follow_observation_action_contracts(tmp_path: Path) -> None:
    if shutil.which("xacro") is None:
        pytest.skip("xacro CLI is not installed")
    pytest.importorskip("mujoco")

    xacro_path = tmp_path / "minimal.urdf.xacro"
    xacro_path.write_text(MINIMAL_URDF)
    model_path = build_mujoco_model(
        xacro_path=xacro_path,
        output_path=tmp_path / "pawy.xml",
        description_root=tmp_path,
    )
    env = PawyEnv(
        model_path=model_path,
        config=EnvConfig(randomize_initial_conditions=False, randomize_domain=False),
    )

    observation, info = env.reset(seed=1)
    assert observation.shape == (OBSERVATION_SIZE,)
    np.testing.assert_allclose(observation[:4], [0.0, 0.0, 0.0, 1.0])
    assert info["fell"] is False

    next_observation, reward, terminated, truncated, step_info = env.step(
        np.zeros(ACTION_SIZE, dtype=np.float32)
    )
    assert next_observation.shape == (OBSERVATION_SIZE,)
    assert isinstance(reward, float)
    assert isinstance(terminated, bool)
    assert truncated is False
    assert step_info["fell"] is terminated

    env.close()
