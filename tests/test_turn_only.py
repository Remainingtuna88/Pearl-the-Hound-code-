"""Turn-only mode (MENTORPI_TURN_ONLY=1): the car turns in place to keep facing
the target and never drives forward. Added 2026-10-22."""
import time

import pytest

from mentorpi import config
from mentorpi.actions import goal as G
from mentorpi.actions import reactive as R

from test_reactive import fast, LidarRobot, ctx_for, see, run  # noqa: F401  (fast is a fixture)


@pytest.fixture
def turn_only(fast, monkeypatch):
    monkeypatch.setenv("MENTORPI_TURN_ONLY", "1")


def never_forward(robot):
    return all(vx == 0.0 for vx, _, _ in robot.cmds)


def test_switch_is_off_by_default(monkeypatch):
    monkeypatch.delenv("MENTORPI_TURN_ONLY", raising=False)
    assert R.turn_only() is False


def test_watch_turns_toward_target_and_never_drives(turn_only):
    robot = LidarRobot(min_forward=3.0, bins={0: 3.0, 30: 3.0})
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    term = run(ex, c, 0.5, each=lambda: see(c.state, 30.0))
    assert term is None                                   # watching never "arrives"
    assert any(wz > 0 for _, _, wz in robot.cmds)          # turned left toward +30 deg
    assert never_forward(robot)


def test_watch_does_not_arrive_when_close_and_centred(turn_only):
    # In normal mode this is "within standoff" -> SUCCEEDED. Turn-only keeps watching.
    robot = LidarRobot(min_forward=1.0, bins={0: 1.0})
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    term = run(ex, c, 0.5, each=lambda: see(c.state, 0.0))
    assert term is None
    assert robot.cmds == [] or never_forward(robot)


def test_watch_close_target_off_centre_still_turns(turn_only):
    # the table case: person 1 m away, to the right -> turn right, don't stop
    robot = LidarRobot(min_forward=1.0, bins={-25: 1.0})
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, -25.0)
    ex.tick(c)
    vx, _, wz = robot.cmds[0]
    assert vx == 0.0 and wz < 0


def test_watch_one_miss_looks_again_without_turning(turn_only):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, None, match=False)
    ex.tick(c)
    assert ex.misses == 1 and c.robot.cmds == [] and ex.phase == "look"


def test_watch_lost_turns_the_way_the_target_was_moving(turn_only):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, -20.0); ex.tick(c)                       # seen to the right -> turns right
    assert ex.last_dir == -1.0
    run(ex, c, 0.2)                                       # finish that turn
    n = len(c.robot.cmds)
    for _ in range(2):                                    # two misses
        see(c.state, None, match=False)
        run(ex, c, 0.1)
    new = c.robot.cmds[n:]
    assert any(wz < 0 for _, _, wz in new)                # kept turning right, after the target
    assert never_forward(c.robot)


def test_watch_gives_up_after_about_a_full_turn(turn_only):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    term = run(ex, c, 5.0, each=lambda: see(c.state, None, match=False))
    assert term and term[0] == G.ABORTED and term[1] == G.R_TARGET_LOST
    assert ex.misses == R.TURN_ONLY_LOST_TURNS + 2
    assert never_forward(c.robot)


def test_watch_model_error_is_not_a_miss(turn_only):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    t = time.time() + 0.001
    from mentorpi.state import VisionResult
    c.state.set_vision(VisionResult(match=False, ok=False, error="timeout", ts=t, frame_ts=t))
    ex.tick(c)
    assert ex.misses == 0 and c.robot.cmds == []


def test_watch_refreshes_ttl_evidence(turn_only):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    c.goal.evidence_ts = time.time() - 100                # old evidence would expire the 45 s TTL
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0); ex.tick(c)
    assert time.time() - c.goal.evidence_ts < 1.0


def test_watch_needs_mecanum(turn_only, monkeypatch):
    monkeypatch.setattr(config, "CHASSIS_VARIANT", "ackermann")
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 40.0)
    term = ex.tick(c)
    assert term and term[1] == G.R_PATH_BLOCKED and "mecanum" in term[2]
    assert c.robot.cmds == []


def test_explore_turns_only_never_creeps(turn_only, monkeypatch):
    monkeypatch.setattr(config, "REACTIVE_MAX_CREEP_TOTAL_M", 2.0)
    c = ctx_for("explore_until_found", {"ttl_seconds": 60})
    ex = R.ReactiveExplore(); ex.start(c)
    run(ex, c, 2.0, each=lambda: see(c.state, None, match=False))
    assert ex.turns > 360 / config.REACTIVE_SEARCH_STEP_DEG   # went round more than once
    assert ex.creeps == 0 and never_forward(c.robot)


def test_retreat_turns_away_only(turn_only):
    c = ctx_for("reposition_for_concealment")
    see(c.state, 20.0)
    ex = R.ReactiveRetreat(); ex.start(c)
    term = run(ex, c, 2.0)
    assert term and term[0] == G.SUCCEEDED and "turn-only" in term[2] and "retreated 0.0" in term[2]
    assert any(wz != 0 for _, _, wz in c.robot.cmds)
    assert never_forward(c.robot)


def test_forward_safety_net(turn_only):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    ex._start_forward(c, 0.4)
    assert ex.phase == "look" and never_forward(c.robot)


def test_normal_mode_still_drives_when_switch_off(fast, monkeypatch):
    monkeypatch.delenv("MENTORPI_TURN_ONLY", raising=False)
    robot = LidarRobot(min_forward=3.0, bins={0: 3.0})
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0); ex.tick(c)
    assert robot.cmds[0][0] > 0
