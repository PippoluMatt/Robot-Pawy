from pathlib import Path

from pawy.config import load_config


def test_default_config_has_explicit_ppo_defaults() -> None:
    config = load_config(None)

    assert config.ppo.learning_rate == 3e-4
    assert config.ppo.n_steps == 2048
    assert config.ppo.batch_size == 256
    assert config.ppo.num_envs == 8


def test_load_config_applies_nested_yaml_overrides(tmp_path: Path) -> None:
    config_path = tmp_path / "config.yaml"
    config_path.write_text(
        """
training:
  total_timesteps: 1234
ppo:
  learning_rate: 0.001
env:
  sigma_wz: 0.9
model:
  output_path: build/custom.xml
""".strip()
    )

    config = load_config(config_path)

    assert config.training.total_timesteps == 1234
    assert config.ppo.learning_rate == 0.001
    assert config.env.sigma_wz == 0.9
    assert config.model.output_path == Path("build/custom.xml")
