"""CLI entry point for Pawy training pipeline."""

import argparse
import sys
from pathlib import Path

from pawy.config import load_config
from pawy.train import train_policy


def main(argv: list[str] | None = None) -> int:
    """Main entry point for the ``train`` console script."""
    parser = argparse.ArgumentParser(
        prog="train",
        description="Pawy — RL training pipeline for ONNX policy export",
    )
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="Path to YAML config file for training hyperparameters",
    )
    parser.add_argument(
        "--export",
        type=str,
        default=None,
        help="Path to export the trained ONNX model",
    )
    args = parser.parse_args(argv)

    config = load_config(args.config)
    if args.export is not None:
        config.export.path = Path(args.export)

    result = train_policy(config)
    print("Pawy training complete")
    print(f"  model:         {result.model_path}")
    print(f"  policy:        {result.policy_path}")
    print(f"  vecnormalize:  {result.vecnormalize_path}")
    print(f"  onnx:          {result.onnx_path or '(not exported)'}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
