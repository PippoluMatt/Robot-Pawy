from pawy.curriculum import CommandRange, Curriculum, CurriculumStage


def test_curriculum_advances_after_reward_and_fall_rate_gate() -> None:
    curriculum = Curriculum(
        stages=(
            CurriculumStage(
                command_range=CommandRange(vx_min=0.0, vx_max=0.0, wz_min=0.0, wz_max=0.0),
                mean_reward_threshold=10.0,
                fall_rate_cap=0.05,
            ),
            CurriculumStage(
                command_range=CommandRange(vx_min=-0.3, vx_max=0.5, wz_min=0.0, wz_max=0.0),
                mean_reward_threshold=None,
                fall_rate_cap=None,
            ),
        ),
        window_size=3,
    )

    assert curriculum.current_stage_index == 0
    assert not curriculum.record_episode(10.0, fell=False)
    assert not curriculum.record_episode(11.0, fell=False)
    assert curriculum.record_episode(12.0, fell=False)
    assert curriculum.current_stage_index == 1


def test_curriculum_does_not_advance_when_fall_rate_is_too_high() -> None:
    curriculum = Curriculum(
        stages=(
            CurriculumStage(
                command_range=CommandRange(vx_min=0.0, vx_max=0.0, wz_min=0.0, wz_max=0.0),
                mean_reward_threshold=10.0,
                fall_rate_cap=0.05,
            ),
            CurriculumStage(
                command_range=CommandRange(vx_min=-0.3, vx_max=0.5, wz_min=0.0, wz_max=0.0),
                mean_reward_threshold=None,
                fall_rate_cap=None,
            ),
        ),
        window_size=3,
    )

    curriculum.record_episode(20.0, fell=True)
    curriculum.record_episode(20.0, fell=False)
    assert not curriculum.record_episode(20.0, fell=False)
    assert curriculum.current_stage_index == 0
