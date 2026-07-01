# Pawy

RL training pipeline for AI policy exported using ONNX.

## Setup

```bash
cd pawy_training
python -m venv .venv
source .venv/bin/activate

# Install Poetry
pip install poetry

# Install dependencies (CPU torch)
poetry install
```

### GPU Support (CUDA torch)

If you need GPU-accelerated training, install the CUDA build of PyTorch
**before** running `poetry install`:

```bash
# Example for CUDA 12.4 — adjust for your CUDA version
pip install torch --index-url https://download.pytorch.org/whl/cu124

# Then install the rest
poetry install --no-root  # skips re-resolving torch
```

## Usage

```bash
train --config config.yaml --export model.onnx
```

If `env.model_path` is omitted, the CLI builds `model.output_path` from the
`pawy_description` xacro source before training.

Minimal short-run config:

```yaml
model:
  output_path: build/pawy_mujoco.xml

training:
  total_timesteps: 1000000
  save_path: build/pawy_ppo.zip

ppo:
  num_envs: 8
  n_steps: 2048
  batch_size: 256

export:
  path: build/pawy_policy.onnx
```

## Development

```bash
# Run tests
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 poetry run pytest

# Lint
poetry run ruff check .
poetry run ruff format .
```

## Project Structure

```
pawy_training/
├── pyproject.toml       # Poetry 2.x project definition
├── COLCON_IGNORE        # Tells colcon to skip this directory
├── README.md
├── pawy/
│   ├── cli.py           # Entry point: `train` console script
│   ├── envs/            # Gymnasium + MuJoCo environment
│   ├── train.py         # PPO training orchestration
│   └── export.py        # ONNX export with baked observation normalization
└── tests/
    └── test_*.py
```

This repo lives alongside `src/` which contains ROS2 packages. The
training pipeline has **no ROS2 dependencies** — it trains in pure
Python and exports an ONNX model that ROS2 nodes load at runtime.
