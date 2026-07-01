"""Curriculum state and command ranges for Pawy training."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Protocol


class UniformSampler(Protocol):
    def uniform(self, low: float, high: float) -> float: ...


@dataclass(frozen=True)
class CommandRange:
    vx_min: float
    vx_max: float
    wz_min: float
    wz_max: float

    def sample(self, rng: UniformSampler) -> tuple[float, float]:
        return (
            float(rng.uniform(self.vx_min, self.vx_max)),
            float(rng.uniform(self.wz_min, self.wz_max)),
        )


@dataclass(frozen=True)
class CurriculumStage:
    command_range: CommandRange
    mean_reward_threshold: float | None
    fall_rate_cap: float | None


DEFAULT_CURRICULUM_STAGES = (
    CurriculumStage(CommandRange(0.0, 0.0, 0.0, 0.0), 10.0, 0.05),
    CurriculumStage(CommandRange(-0.3, 0.5, 0.0, 0.0), 12.0, 0.08),
    CurriculumStage(CommandRange(-0.3, 0.7, -0.8, 0.8), 13.0, 0.10),
    CurriculumStage(CommandRange(-0.5, 1.0, -1.5, 1.5), None, None),
)


@dataclass
class Curriculum:
    stages: tuple[CurriculumStage, ...] = DEFAULT_CURRICULUM_STAGES
    window_size: int = 100
    current_stage_index: int = 0

    def __post_init__(self) -> None:
        if not self.stages:
            raise ValueError("Curriculum requires at least one stage")
        self._episode_rewards: deque[float] = deque(maxlen=self.window_size)
        self._episode_falls: deque[bool] = deque(maxlen=self.window_size)

    @property
    def current_stage(self) -> CurriculumStage:
        return self.stages[self.current_stage_index]

    def record_episode(self, reward: float, *, fell: bool) -> bool:
        self._episode_rewards.append(float(reward))
        self._episode_falls.append(bool(fell))
        if self._should_advance():
            self.current_stage_index += 1
            self._episode_rewards.clear()
            self._episode_falls.clear()
            return True
        return False

    def _should_advance(self) -> bool:
        if self.current_stage_index >= len(self.stages) - 1:
            return False
        if len(self._episode_rewards) < self.window_size:
            return False

        stage = self.current_stage
        if stage.mean_reward_threshold is None or stage.fall_rate_cap is None:
            return False

        mean_reward = sum(self._episode_rewards) / len(self._episode_rewards)
        fall_rate = sum(self._episode_falls) / len(self._episode_falls)
        return mean_reward >= stage.mean_reward_threshold and fall_rate <= stage.fall_rate_cap
