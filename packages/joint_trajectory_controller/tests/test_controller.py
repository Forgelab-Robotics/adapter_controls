from __future__ import annotations

from pathlib import Path

import pytest
from forge_joint_trajectory_controller.config import (
    ControllerConfig,
    controller_config_from_mapping,
    load_config,
)
from forge_joint_trajectory_controller.controller import JointTrajectoryController
from forge_msgs import (
    FollowJointTrajectoryGoal,
    JointState,
    JointTolerance,
    JointTrajectory,
    JointTrajectoryPoint,
)


def _config(**overrides: object) -> ControllerConfig:
    values: dict[str, object] = {
        "joint_names": ("j1", "j2"),
        "feedback_timeout_ns": 100,
        "start_position_tolerance": 0.1,
        "path_position_tolerance": 0.2,
        "goal_position_tolerance": 0.02,
        "goal_velocity_tolerance": 0.05,
        "goal_time_tolerance_ns": 50,
    }
    values.update(overrides)
    if "path_abort_tolerance" not in values:
        values["path_abort_tolerance"] = max(0.5, float(values["path_position_tolerance"]))
    return ControllerConfig(**values)  # type: ignore[arg-type]


def _state(
    positions: tuple[float, float] = (0.0, 0.0),
    velocities: tuple[float, float] | None = (0.0, 0.0),
    *,
    reversed_order: bool = False,
) -> JointState:
    names = ["j1", "j2"]
    pos = list(positions)
    vel = [] if velocities is None else list(velocities)
    if reversed_order:
        names.reverse()
        pos.reverse()
        vel.reverse()
    return JointState(name=names, position=pos, velocity=vel, effort=[])


def _goal(
    target: tuple[float, float] = (1.0, -1.0),
    *,
    first: tuple[float, float] = (0.0, 0.0),
    duration_ns: int = 100,
    first_time_ns: int = 0,
    path_tolerance: list[JointTolerance] | None = None,
    goal_tolerance: list[JointTolerance] | None = None,
    goal_time_tolerance_ns: int | None = None,
) -> FollowJointTrajectoryGoal:
    points = [
        JointTrajectoryPoint(
            positions=list(first),
            velocities=[],
            accelerations=[],
            effort=[],
            time_from_start_ns=first_time_ns,
        )
    ]
    if duration_ns != first_time_ns:
        points.append(
            JointTrajectoryPoint(
                positions=list(target),
                velocities=[],
                accelerations=[],
                effort=[],
                time_from_start_ns=duration_ns,
            )
        )
    return FollowJointTrajectoryGoal(
        trajectory=JointTrajectory(joint_names=["j1", "j2"], points=points),
        path_tolerance=path_tolerance or [],
        goal_tolerance=goal_tolerance or [],
        goal_time_tolerance_ns=goal_time_tolerance_ns,
    )


def test_requires_fresh_complete_feedback_and_accepts_reordered_state() -> None:
    controller = JointTrajectoryController(_config())

    missing = controller.accept_goal("missing", _goal(), 0)
    assert missing is not None
    assert missing.result is not None
    assert missing.result.error_code == "NO_FRESH_ROBOT_STATE"

    with pytest.raises(ValueError, match="missing"):
        controller.update_joint_state(
            JointState(name=["j1"], position=[0.0], velocity=[], effort=[]),
            1,
        )

    controller.update_joint_state(_state(reversed_order=True), 2)
    assert controller.accept_goal("accepted", _goal(), 2) is None
    assert controller.active_goal_id == "accepted"


def test_rejects_busy_start_mismatch_and_wrong_joint_order() -> None:
    controller = JointTrajectoryController(_config())
    controller.update_joint_state(_state(), 0)

    wrong_order = _goal()
    wrong_order.trajectory.joint_names = ["j2", "j1"]
    wrong = controller.accept_goal("wrong", wrong_order, 0)
    assert wrong is not None and wrong.result is not None
    assert wrong.result.error_code == "INVALID_JOINTS"

    mismatch = controller.accept_goal("mismatch", _goal(first=(0.5, 0.0)), 0)
    assert mismatch is not None and mismatch.result is not None
    assert mismatch.result.error_code == "START_STATE_MISMATCH"

    assert controller.accept_goal("active", _goal(), 0) is None
    with pytest.raises(ValueError, match="different payload"):
        controller.accept_goal("active", _goal(target=(0.5, -0.5)), 0)
    assert controller.active_goal_id == "active"
    busy = controller.accept_goal("busy", _goal(), 0)
    assert busy is not None and busy.result is not None
    assert busy.result.error_code == "BUSY"


def test_tick_emits_full_position_command_and_feedback() -> None:
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state(), 0)
    controller.accept_goal("goal", _goal(), 0)

    output = controller.tick(25)

    assert output is not None
    assert output.goal_id == "goal"
    assert output.command is not None
    assert output.command.name == ["j1", "j2"]
    assert output.command.mode == "position"
    assert output.command.position == pytest.approx([0.25, -0.25])
    assert output.feedback is not None
    assert output.feedback.elapsed_ns == 25


def test_path_violation_aborts_and_holds_actual() -> None:
    controller = JointTrajectoryController(
        _config(path_position_tolerance=0.01, path_abort_tolerance=0.01)
    )
    controller.update_joint_state(_state(), 0)
    controller.accept_goal("goal", _goal(), 0)

    output = controller.tick(25)

    assert output is not None and output.result is not None
    assert output.result.error_code == "PATH_TOLERANCE_VIOLATED"
    assert output.goal_status == "aborted"
    assert output.command is not None
    assert output.command.position == [0.0, 0.0]
    assert controller.state == "HOLDING"
    hold = controller.tick(26)
    assert hold is not None and hold.command is not None
    assert hold.command.position == [0.0, 0.0]


def test_feedback_stale_aborts_and_holds() -> None:
    controller = JointTrajectoryController(
        _config(feedback_timeout_ns=10, path_position_tolerance=2.0)
    )
    controller.update_joint_state(_state(), 0)
    controller.accept_goal("goal", _goal(), 0)

    output = controller.tick(11)

    assert output is not None and output.result is not None
    assert output.result.error_code == "FEEDBACK_STALE"
    assert output.goal_status == "aborted"
    assert output.command is not None
    assert output.command.position == [0.0, 0.0]


def test_cancel_is_goal_scoped_idempotent_and_holds_actual() -> None:
    controller = JointTrajectoryController(_config())
    controller.update_joint_state(_state((0.2, -0.1)), 0)
    assert (
        controller.accept_goal(
            "goal",
            _goal(first_time_ns=100, duration_ns=100),
            0,
        )
        is None
    )

    assert controller.cancel_goal("other", 1) is None
    canceled = controller.cancel_goal("goal", 1)
    assert canceled is not None and canceled.result is not None
    assert canceled.result.error_code == "CANCELED"
    assert canceled.goal_status == "canceled"
    assert canceled.command is not None
    assert canceled.command.position == [0.2, -0.1]
    cached_cancel = controller.cancel_goal("goal", 2)
    assert cached_cancel is not None
    assert cached_cancel.result == canceled.result
    assert cached_cancel.command is None
    assert cached_cancel.feedback is None
    cached_goal = controller.accept_goal("goal", _goal(), 2)
    assert cached_goal == cached_cancel


def test_settles_then_succeeds_and_holds_final_target() -> None:
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state(), 0)
    controller.accept_goal("goal", _goal(), 0)

    controller.update_joint_state(_state((0.98, -0.98), (0.2, -0.2)), 100)
    settling = controller.tick(100)
    assert settling is not None and settling.result is None
    assert controller.state == "SETTLING"

    controller.update_joint_state(_state((1.0, -1.0), (0.0, 0.0)), 120)
    succeeded = controller.tick(120)
    assert succeeded is not None and succeeded.result is not None
    assert succeeded.result.error_code == "SUCCESS"
    assert succeeded.goal_status == "succeeded"
    assert succeeded.command is not None
    assert succeeded.command.position == [1.0, -1.0]
    assert controller.tick(121).command.position == [1.0, -1.0]  # type: ignore[union-attr]


def test_goal_tolerance_timeout_and_override_validation() -> None:
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state(), 0)
    unsupported = _goal(path_tolerance=[JointTolerance(joint_name="j1", velocity=0.1)])
    invalid = controller.accept_goal("invalid", unsupported, 0)
    assert invalid is not None and invalid.result is not None
    assert invalid.result.error_code == "INVALID_GOAL"

    controller.accept_goal("goal", _goal(goal_time_tolerance_ns=10), 0)
    controller.update_joint_state(_state(), 100)
    assert controller.tick(100).result is None  # type: ignore[union-attr]
    controller.update_joint_state(_state(), 111)
    timed_out = controller.tick(111)
    assert timed_out is not None and timed_out.result is not None
    assert timed_out.result.error_code == "GOAL_TOLERANCE_VIOLATED"


def test_goal_velocity_tolerance_compares_desired_and_actual() -> None:
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state(), 0)
    goal = FollowJointTrajectoryGoal(
        trajectory=JointTrajectory(
            joint_names=["j1", "j2"],
            points=[
                JointTrajectoryPoint(
                    positions=[0.0, 0.0],
                    velocities=[0.0, 0.0],
                    accelerations=[],
                    effort=[],
                    time_from_start_ns=0,
                ),
                JointTrajectoryPoint(
                    positions=[1.0, -1.0],
                    velocities=[1.0, -1.0],
                    accelerations=[],
                    effort=[],
                    time_from_start_ns=100,
                ),
            ],
        ),
        path_tolerance=[],
        goal_tolerance=[],
        goal_time_tolerance_ns=None,
    )
    assert controller.accept_goal("moving-end", goal, 0) is None
    controller.update_joint_state(_state((1.0, -1.0), (1.0, -1.0)), 100)

    output = controller.tick(100)

    assert output is not None and output.result is not None
    assert output.result.error_code == "SUCCESS"


def test_moderate_tracking_lag_does_not_abort() -> None:
    """A lag inside the hard band is normal; plant capability is not judged per tick."""
    controller = JointTrajectoryController(_config(path_abort_tolerance=0.5))
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal("goal", _goal(), 0) is None

    controller.update_joint_state(_state(positions=(0.0, 0.0)), 25)
    output = controller.tick(25)

    assert output is not None
    assert output.result is None
    assert output.command is not None


def test_hard_deviation_aborts_and_reports_the_joint() -> None:
    controller = JointTrajectoryController(_config(path_abort_tolerance=0.5))
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal(
        "goal", _goal(target=(0.2, -2.0), duration_ns=1_000_000_000), 0
    ) is None

    controller.update_joint_state(_state(positions=(0.0, 0.0)), 500_000_000)
    output = controller.tick(500_000_000)

    assert output is not None and output.result is not None
    assert output.result.error_code == "PATH_TOLERANCE_VIOLATED"
    assert "j2" in output.result.message
    assert "exceeds abort tolerance" in output.result.message


def test_stalled_plant_aborts_after_the_window() -> None:
    """Reference keeps moving while the plant never moves -> stall abort."""
    controller = JointTrajectoryController(
        _config(path_abort_tolerance=5.0, stuck_window_ns=200_000_000)
    )
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal("goal", _goal(duration_ns=2_000_000_000), 0) is None

    for elapsed_ns in (0, 50_000_000, 100_000_000, 199_000_000):
        controller.update_joint_state(_state(), elapsed_ns)
        output = controller.tick(elapsed_ns)
        assert output is not None and output.result is None

    # The first tick after the window has elapsed is slightly late.
    controller.update_joint_state(_state(), 201_000_000)
    result = controller.tick(201_000_000)
    assert result is not None and result.result is not None
    assert result.result.error_code == "PATH_TOLERANCE_VIOLATED"
    assert "no measurable progress" in result.result.message


def test_abort_keeps_commanding_the_measured_position() -> None:
    """Recovery is deliberately trivial: hold the measured pose, no decel ramp, no retry."""
    controller = JointTrajectoryController(
        _config(path_position_tolerance=0.01, path_abort_tolerance=0.01)
    )
    controller.update_joint_state(_state(positions=(0.3, -0.4)), 0)
    controller.accept_goal("goal", _goal(first=(0.3, -0.4)), 0)

    aborted = controller.tick(25)
    assert aborted is not None and aborted.result is not None
    assert aborted.result.error_code == "PATH_TOLERANCE_VIOLATED"
    assert controller.state == "HOLDING"

    # Every later tick keeps commanding the position measured at the abort.
    for elapsed_ns in range(30, 200, 10):
        controller.update_joint_state(_state(positions=(0.3, -0.4)), elapsed_ns)
        hold = controller.tick(elapsed_ns)
        assert hold is not None, "the controller must keep holding after an abort"
        assert hold.result is None
        assert hold.command is not None
        assert hold.command.mode == "position"
        assert hold.command.position == pytest.approx([0.3, -0.4])


# --- Cancel braking and multi-frame stillness reconciliation ---------------------


def test_cancel_config_defaults() -> None:
    config = _config()

    assert config.cancel_velocity_tolerance == 0.02
    assert config.cancel_stationary_frames == 3
    assert config.cancel_settle_timeout_ns == 500_000_000


@pytest.mark.parametrize("value", [-0.01, float("nan"), float("inf")])
def test_cancel_velocity_tolerance_must_be_finite_and_non_negative(value: float) -> None:
    message = "cancel_velocity_tolerance must be finite and non-negative"
    with pytest.raises(ValueError, match=message):
        _config(cancel_velocity_tolerance=value)


@pytest.mark.parametrize("value", [0, -1, True, 1.5, "3", None])
def test_cancel_stationary_frames_must_be_a_positive_integer(value: object) -> None:
    with pytest.raises(ValueError, match="cancel_stationary_frames must be a positive integer"):
        _config(cancel_stationary_frames=value)


@pytest.mark.parametrize("value", [-1, True, 1.5, "500"])
def test_cancel_settle_timeout_must_be_a_non_negative_integer_ns(value: object) -> None:
    with pytest.raises(ValueError, match="cancel_settle_timeout_ns"):
        _config(cancel_settle_timeout_ns=value)


def test_controller_config_from_mapping_parses_cancel_fields() -> None:
    config = controller_config_from_mapping(
        {
            "joint_names": ["j1", "j2"],
            "cancel_velocity_tolerance": 0.05,
            "cancel_stationary_frames": 5,
            "cancel_settle_timeout_ms": 250,
        }
    )

    assert config.cancel_velocity_tolerance == 0.05
    assert config.cancel_stationary_frames == 5
    assert config.cancel_settle_timeout_ns == 250_000_000


def test_controller_config_from_mapping_uses_cancel_defaults() -> None:
    config = controller_config_from_mapping({"joint_names": ["j1"]})

    assert config.cancel_velocity_tolerance == 0.02
    assert config.cancel_stationary_frames == 3
    assert config.cancel_settle_timeout_ns == 500_000_000


@pytest.mark.parametrize(
    "overrides",
    [
        {"cancel_velocity_tolerance": -0.5},
        {"cancel_stationary_frames": 0},
        {"cancel_settle_timeout_ms": -1},
    ],
)
def test_controller_config_from_mapping_rejects_bad_cancel_fields(
    overrides: dict[str, object],
) -> None:
    with pytest.raises(ValueError):
        controller_config_from_mapping({"joint_names": ["j1"], **overrides})


def test_load_config_reads_cancel_fields(tmp_path: Path) -> None:
    path = tmp_path / "controller.yaml"
    path.write_text(
        "joint_names: [j1]\n"
        "cancel_velocity_tolerance: 0.03\n"
        "cancel_stationary_frames: 4\n"
        "cancel_settle_timeout_ms: 750\n",
        encoding="utf-8",
    )

    config = load_config(path)

    assert config.cancel_velocity_tolerance == 0.03
    assert config.cancel_stationary_frames == 4
    assert config.cancel_settle_timeout_ns == 750_000_000


def test_root_and_package_config_examples_parse() -> None:
    from forge_gripper_action_controller.config import load_config as load_gripper_config

    repo_root = Path(__file__).resolve().parents[3]
    jtc_cfg = load_config(repo_root / "config.example.yaml")
    assert len(jtc_cfg.joint_names) == 6
    assert jtc_cfg.cancel_stationary_frames == 3

    gac_cfg = load_gripper_config(
        repo_root / "packages" / "gripper_action_controller" / "config.example.yaml"
    )
    assert gac_cfg.joint_name == "gripper"
    assert gac_cfg.allow_stalling is True


def test_cancel_before_motion_still_finishes_immediately_when_stationary() -> None:
    """A pre-motion cancel of an already still plant stays an instant CANCELED."""
    controller = JointTrajectoryController(_config())
    controller.update_joint_state(_state((0.2, -0.1)), 0)
    assert (
        controller.accept_goal(
            "goal",
            _goal(first_time_ns=100, duration_ns=1_000_000),
            0,
        )
        is None
    )

    canceled = controller.cancel_goal("goal", 1)

    assert canceled is not None and canceled.result is not None
    assert canceled.result.error_code == "CANCELED"
    assert canceled.goal_status == "canceled"
    assert canceled.command is not None
    assert canceled.command.position == pytest.approx([0.2, -0.1])
    assert controller.state == "HOLDING"
    assert controller.active_goal_id is None


def test_cancel_before_first_tick_brakes_when_the_arm_is_already_moving() -> None:
    """`sequence == 0` alone is not proof of stillness: only velocity is."""
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state((0.2, -0.2), (0.5, -0.5)), 0)
    assert (
        controller.accept_goal(
            "goal",
            _goal(first_time_ns=100, duration_ns=1_000_000),
            0,
        )
        is None
    )

    braking = controller.cancel_goal("goal", 1)

    assert braking is not None
    assert braking.result is None
    assert braking.goal_status is None
    assert braking.command is not None
    assert braking.command.position == pytest.approx([0.2, -0.2])
    assert controller.state == "BRAKING"
    assert controller.active_goal_id == "goal"


def test_in_flight_cancel_brakes_then_reports_canceled_after_three_still_frames() -> None:
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal("goal", _goal(duration_ns=1_000_000_000), 0) is None

    controller.update_joint_state(_state((0.1, -0.1), (0.4, -0.4)), 20)
    moving = controller.tick(20)
    assert moving is not None and moving.result is None

    braking = controller.cancel_goal("goal", 25)
    assert braking is not None
    assert braking.result is None, "a cancel must not report a result while coasting"
    assert braking.goal_status is None
    assert braking.command is not None
    assert braking.command.position == pytest.approx([0.1, -0.1])
    assert controller.state == "BRAKING"
    assert controller.active_goal_id == "goal"

    # `motion_server` retries the child cancel every 100 ms: stay in BRAKING.
    assert controller.cancel_goal("goal", 26) is None
    assert controller.cancel_goal("goal", 27) is None
    assert controller.state == "BRAKING"
    assert controller.active_goal_id == "goal"

    # A brand new trajectory must not start while the arm is still coasting.
    busy = controller.accept_goal("other", _goal(target=(0.2, -0.2)), 28)
    assert busy is not None and busy.result is not None
    assert busy.result.error_code == "BUSY"
    assert controller.state == "BRAKING"

    # Coast-down: hold the live measured pose, never the stale pre-brake pose.
    controller.update_joint_state(_state((0.14, -0.14), (0.3, -0.3)), 40)
    coasting = controller.tick(40)
    assert coasting is not None and coasting.result is None
    assert coasting.command is not None
    assert coasting.command.position == pytest.approx([0.14, -0.14])

    # Stillness frame 1 latches the apex; CANCELED is still not reported.
    controller.update_joint_state(_state((0.18, -0.18), (0.0, 0.0)), 60)
    first_still = controller.tick(60)
    assert first_still is not None and first_still.result is None
    assert first_still.command is not None
    assert first_still.command.position == pytest.approx([0.18, -0.18])

    # A cancel retry must not reset the stillness streak.
    assert controller.cancel_goal("goal", 70) is None

    # Stillness frame 2 with encoder jitter inside the tolerance keeps the apex.
    controller.update_joint_state(_state((0.185, -0.181), (0.019, -0.019)), 80)
    second_still = controller.tick(80)
    assert second_still is not None and second_still.result is None
    assert second_still.command is not None
    assert second_still.command.position == pytest.approx([0.18, -0.18])
    assert controller.state == "BRAKING"

    # Stillness frame 3: only now is the arm verifiably stopped.
    controller.update_joint_state(_state((0.182, -0.179), (0.02, -0.02)), 100)
    canceled = controller.tick(100)
    assert canceled is not None and canceled.result is not None
    assert canceled.result.error_code == "CANCELED"
    assert canceled.goal_status == "canceled"
    assert canceled.command is not None
    assert canceled.command.position == pytest.approx([0.18, -0.18])
    assert controller.state == "HOLDING"
    assert controller.active_goal_id is None

    # HOLDING keeps commanding the latched apex, not the jittered last frame.
    settled = controller.tick(101)
    assert settled is not None and settled.result is None
    assert settled.command is not None
    assert settled.command.position == pytest.approx([0.18, -0.18])


def test_braking_stationary_frames_must_be_consecutive() -> None:
    controller = JointTrajectoryController(_config(path_position_tolerance=2.0))
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal("goal", _goal(duration_ns=1_000_000_000), 0) is None
    controller.update_joint_state(_state((0.1, -0.1), (0.4, -0.4)), 20)
    assert controller.tick(20) is not None
    assert controller.cancel_goal("goal", 30) is not None

    controller.update_joint_state(_state((0.12, -0.12), (0.0, 0.0)), 40)
    assert controller.tick(40).result is None  # type: ignore[union-attr]
    controller.update_joint_state(_state((0.13, -0.13), (0.0, 0.0)), 50)
    assert controller.tick(50).result is None  # type: ignore[union-attr]

    # One moving frame resets the streak and clears the latched apex.
    controller.update_joint_state(_state((0.15, -0.15), (0.05, -0.05)), 60)
    moving = controller.tick(60)
    assert moving is not None and moving.result is None
    assert moving.command is not None
    assert moving.command.position == pytest.approx([0.15, -0.15])

    # Three fresh consecutive stationary frames are required after the reset.
    controller.update_joint_state(_state((0.17, -0.17), (0.0, 0.0)), 70)
    fresh = controller.tick(70)
    assert fresh is not None and fresh.result is None
    assert fresh.command is not None
    assert fresh.command.position == pytest.approx([0.17, -0.17])

    controller.update_joint_state(_state((0.18, -0.18), (0.0, 0.0)), 80)
    assert controller.tick(80).result is None  # type: ignore[union-attr]

    controller.update_joint_state(_state((0.19, -0.19), (0.0, 0.0)), 90)
    canceled = controller.tick(90)
    assert canceled is not None and canceled.result is not None
    assert canceled.result.error_code == "CANCELED"
    assert canceled.goal_status == "canceled"
    assert canceled.command is not None
    assert canceled.command.position == pytest.approx([0.17, -0.17])


def test_braking_timeout_aborts_instead_of_claiming_stationary() -> None:
    controller = JointTrajectoryController(
        _config(path_position_tolerance=2.0, cancel_settle_timeout_ns=100)
    )
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal("goal", _goal(duration_ns=1_000_000_000), 0) is None
    controller.update_joint_state(_state((0.1, -0.1), (0.6, -0.6)), 20)
    assert controller.tick(20) is not None
    braking = controller.cancel_goal("goal", 30)
    assert braking is not None and braking.result is None
    assert controller.state == "BRAKING"

    # A cancel retry must not restart the settle window.
    assert controller.cancel_goal("goal", 60) is None

    # Exactly at the deadline the arm is still coasting: keep braking, no result.
    controller.update_joint_state(_state((0.3, -0.3), (0.6, -0.6)), 130)
    still_braking = controller.tick(130)
    assert still_braking is not None and still_braking.result is None
    assert still_braking.command is not None
    assert still_braking.command.position == pytest.approx([0.3, -0.3])

    # Past the deadline: abort at the measured pose, never a false CANCELED.
    controller.update_joint_state(_state((0.33, -0.33), (0.5, -0.5)), 140)
    timed_out = controller.tick(140)
    assert timed_out is not None and timed_out.result is not None
    assert timed_out.result.error_code == "EXECUTION_TIMED_OUT"
    assert timed_out.goal_status == "aborted"
    assert timed_out.command is not None
    assert timed_out.command.position == pytest.approx([0.33, -0.33])
    assert controller.state == "HOLDING"
    assert controller.active_goal_id is None


def test_braking_keeps_the_stale_feedback_guard() -> None:
    controller = JointTrajectoryController(
        _config(path_position_tolerance=2.0, feedback_timeout_ns=10)
    )
    controller.update_joint_state(_state(), 0)
    assert controller.accept_goal("goal", _goal(duration_ns=1_000_000_000), 0) is None
    controller.update_joint_state(_state((0.1, -0.1), (0.4, -0.4)), 20)
    assert controller.tick(20) is not None
    assert controller.cancel_goal("goal", 25) is not None

    stale = controller.tick(40)

    assert stale is not None and stale.result is not None
    assert stale.result.error_code == "FEEDBACK_STALE"
    assert stale.goal_status == "aborted"
    assert stale.command is not None
    assert stale.command.position == pytest.approx([0.1, -0.1])

