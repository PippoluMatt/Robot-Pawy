"""Stable-Baselines3 callbacks for Pawy training."""

from __future__ import annotations

from stable_baselines3.common.callbacks import BaseCallback

from pawy.curriculum import Curriculum


class CurriculumCallback(BaseCallback):
    """Advance the Curriculum from Monitor episode summaries."""

    def __init__(self, curriculum: Curriculum, verbose: int = 0) -> None:
        super().__init__(verbose=verbose)
        self.curriculum = curriculum

    def _on_training_start(self) -> None:
        self._set_command_range()

    def _on_step(self) -> bool:
        for info in self.locals.get("infos", []):
            episode = info.get("episode")
            if episode is None:
                continue
            advanced = self.curriculum.record_episode(
                float(episode["r"]), fell=bool(info.get("fell", False))
            )
            if advanced:
                self._set_command_range()
                if self.verbose:
                    print(f"Advanced Curriculum to stage {self.curriculum.current_stage_index}")
        return True

    def _set_command_range(self) -> None:
        self.training_env.env_method(
            "set_command_range", self.curriculum.current_stage.command_range
        )
