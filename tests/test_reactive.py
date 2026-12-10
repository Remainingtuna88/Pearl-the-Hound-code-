"""Reactive (no-map) navigation mode: executors, safety interplay, validation."""
import time

import pytest

from mentorpi import config
from mentorpi.actions import goal as G
from mentorpi.actions.executors import ExecContext, executor_for
from mentorpi.actions.goal import Goal
from mentorpi.actions import reactive as R
from mentorpi.robot.interface import LidarSummary
from mentorpi.state import SharedState, VisionResult


@pytest.fixture
def fast(monkeypatch):
    """Reactive mode with fast motion so tests run in well under a second each."""
    monkeypatch.setattr(config, "NAV_MODE", "reactive")
    monkeypatch.setattr(config, "CHASSIS_VARIANT", "mecanum")
    monkeypatch.setattr(config, "REACTIVE_TURN_SPEED_RAD_S", 20.0)
    monkeypatch.setattr(config, "REACTIVE_FORWARD_SPEED_MPS", 10.0)
    monkeypatch.setattr(config, "REACTIVE_ACKERMANN_TURN_SPEED_MPS", 5.0)
    monkeypatch.setattr(config, "REACTIVE_LOOK_SETTLE_S", 0.0)
    monkeypatch.setattr(config, "REACTIVE_LOOK_TIMEOUT_S", 0.3)
    R._creep_budget.update({"key": -1.0, "used_m": 0.0, "turned_deg": 0.0})


class LidarRobot:
    """Minimal robot: records commands; lidar is set by the test."""
    def __init__(self, min_forward=3.0, bins=None):
        self.cmds = []
        self.min_forward = min_forward
        self.bins = bins if bins is not None else {0: 3.0}
    def lidar(self):
        # A real scan's min_forward always comes from its per-degree ranges, so an
        # obstacle given as min_forward is also put straight ahead (0 deg).
        bins = dict(self.bins)
        if self.min_forward is not None:
            bins[0] = min(bins.get(0, 99.0), self.min_forward)
        return LidarSummary(ts=time.time(), min_forward=self.min_forward, ranges_by_deg=bins)
    def publish_cmd_vel(self, vx, vy, wz):
        self.cmds.append((vx, vy, wz))
    def pose(self):
        return None


def ctx_for(action, params=None, robot=None):
    state = SharedState()
    state.set_target("red jacket")
    goal = Goal(action=action, params=params or {}, priority=60)
    return ExecContext(robot or LidarRobot(), state, goal)


def see(state, bearing, match=True):
    t = time.time() + 0.001
    state.set_vision(VisionResult(match=match, confidence=0.9 if match else 0.1,
                                  bbox=[0.4, 0.3, 0.6, 0.7] if match else None,
                                  ts=t, frame_ts=t, ok=True, bearing_deg=bearing if match else None))


def run(ex, ctx, until_s=1.0, each=None):
    end = time.time() + until_s
    while time.time() < end:
        if each:
            each()
        term = ex.tick(ctx)
        if term:
            return term
        time.sleep(0.005)
    return None


# ---------------------------------------------------------------- selection
def test_reactive_mode_selects_reactive_executors(fast):
    assert executor_for("approach_target") is R.ReactiveApproach
    assert executor_for("explore_until_found") is R.ReactiveExplore
    assert executor_for("reposition_for_concealment") is R.ReactiveRetreat
    assert executor_for("hold_position").__name__ == "HoldPosition"


def test_nav2_mode_unchanged(monkeypatch):
    monkeypatch.setattr(config, "NAV_MODE", "nav2")
    assert executor_for("approach_target").__name__ == "ApproachTarget"


def test_stub_mode_defaults_to_nav2():
    # the professor demo (plain stub mode) must behave exactly as before
    assert config.STUB_MODE and config.NAV_MODE == "nav2"


# ---------------------------------------------------------------- approach
def test_approach_turns_toward_target_first(fast):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 30.0)
    ex.tick(c)
    vx, _, wz = c.robot.cmds[0]
    assert vx == 0.0 and wz > 0           # +bearing = left = positive yaw rate, turn in place


def test_approach_drives_forward_when_aligned_and_stops_at_standoff(fast):
    robot = LidarRobot(min_forward=3.0, bins={0: 3.0})
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0)
    ex.tick(c)
    assert robot.cmds[0][0] > 0 and robot.cmds[0][2] == 0.0
    robot.bins = {0: 1.5}; robot.min_forward = 1.5
    term = run(ex, c, 1.0, each=lambda: see(c.state, 0.0))
    assert term and term[0] == G.SUCCEEDED and "standoff" in term[2]


def test_approach_never_reverses(fast):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    run(ex, c, 0.5, each=lambda: see(c.state, -40.0))
    assert all(vx >= 0 for vx, _, _ in c.robot.cmds)


def test_approach_gives_up_when_target_not_seen_twice(fast):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    term = run(ex, c, 1.0, each=lambda: see(c.state, None, match=False))
    assert term and term[1] == G.R_TARGET_LOST


def test_ackermann_without_room_cannot_turn(fast, monkeypatch):
    monkeypatch.setattr(config, "CHASSIS_VARIANT", "ackermann")
    robot = LidarRobot(min_forward=0.5)
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 40.0)
    term = ex.tick(c)
    assert term and term[1] == G.R_PATH_BLOCKED and robot.cmds == []


def test_ackermann_turns_by_moving_forward(fast, monkeypatch):
    monkeypatch.setattr(config, "CHASSIS_VARIANT", "ackermann")
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 40.0)
    ex.tick(c)
    vx, _, wz = c.robot.cmds[0]
    assert vx > 0 and wz > 0


# ---------------------------------------------------------------- explore
def test_explore_succeeds_when_target_seen(fast):
    c = ctx_for("explore_until_found", {"ttl_seconds": 60})
    ex = R.ReactiveExplore(); ex.start(c)
    see(c.state, 5.0)
    term = ex.tick(c)
    assert term and term[1] == G.R_TARGET_FOUND


def test_explore_turns_then_creeps_within_budget(fast, monkeypatch):
    monkeypatch.setattr(config, "REACTIVE_MAX_CREEP_TOTAL_M", 1.0)
    c = ctx_for("explore_until_found", {"ttl_seconds": 60})
    ex = R.ReactiveExplore(); ex.start(c)
    run(ex, c, 3.0, each=lambda: see(c.state, None, match=False))
    assert ex.turns >= 10                         # at least one full revolution of 35° steps
    assert 1 <= ex.creeps <= 3
    assert R._creep_budget["used_m"] <= 1.0 + 1e-6
    assert all(vx >= 0 for vx, _, _ in c.robot.cmds)


def test_explore_progress_survives_a_new_goal(fast):
    c = ctx_for("explore_until_found", {"ttl_seconds": 60})
    ex = R.ReactiveExplore(); ex.start(c)
    run(ex, c, 0.3, each=lambda: see(c.state, None, match=False))
    turned = R._creep_budget["turned_deg"]
    assert turned > 0
    ex2 = R.ReactiveExplore()                      # e.g. after a safety stop aborted the first goal
    c2 = ExecContext(c.robot, c.state, Goal(action="explore_until_found", params={"ttl_seconds": 60}, priority=20))
    ex2.start(c2)
    assert R._creep_budget["turned_deg"] == turned  # continues, does not restart from zero


def test_explore_does_not_creep_without_clearance(fast):
    robot = LidarRobot(min_forward=0.7)          # less than REACTIVE_CREEP_CLEARANCE_M
    c = ctx_for("explore_until_found", {"ttl_seconds": 60}, robot)
    ex = R.ReactiveExplore(); ex.start(c)
    run(ex, c, 1.5, each=lambda: see(c.state, None, match=False))
    assert ex.creeps == 0 and ex.turns > 0


def test_forward_move_stops_early_near_obstacle(fast, monkeypatch):
    monkeypatch.setattr(config, "REACTIVE_FORWARD_SPEED_MPS", 0.1)   # slow: the move would take seconds
    robot = LidarRobot(min_forward=3.0)
    c = ctx_for("explore_until_found", {"ttl_seconds": 60}, robot)
    ex = R.ReactiveExplore(); ex.start(c)
    ex._start_forward(c, 0.5)
    robot.min_forward = 0.4                       # obstacle appears
    ex.tick(c)
    assert ex.phase == "look" and ex.blocked and robot.cmds[-1] == (0.0, 0.0, 0.0)


# ---------------------------------------------------------------- hide (retreat)
def test_retreat_turns_away_then_backs_off(fast):
    c = ctx_for("reposition_for_concealment")
    see(c.state, 20.0)                            # target 20° left -> turn ~160° right
    ex = R.ReactiveRetreat(); ex.start(c)
    assert ex.turns_left and sum(ex.turns_left) < -150
    term = run(ex, c, 2.0)
    assert term and term[0] == G.SUCCEEDED and "retreated" in term[2]
    assert any(vx > 0 and wz == 0 for vx, _, wz in c.robot.cmds)


def test_cancel_sends_stop(fast):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0); ex.tick(c)
    ex.cancel(c)
    assert c.robot.cmds[-1] == (0.0, 0.0, 0.0)


# ---------------------------------------------------------------- validation / safety interplay
def test_reactive_validation_does_not_need_pose_or_map_points(fast, world):
    state, robot, m = world
    robot._pose = None
    robot.pose = lambda: None
    state.set_vision(VisionResult(match=True, confidence=0.9, bbox=[0.4, 0.4, 0.6, 0.6],
                                  ts=time.time(), frame_ts=time.time(), ok=True, bearing_deg=0.0))
    assert m.submit(Goal(action="approach_target", params={"standoff_meters": 1.5}, priority=60)).state == G.EXECUTING
    assert m.submit(Goal(action="reposition_for_concealment", params={}, priority=70)).state == G.EXECUTING


def test_navigate_to_zone_refused_in_reactive_mode(fast, world):
    _, _, m = world
    goal = m.submit(Goal(action="navigate_to_zone", params={"zone_id": "zone_a"}, priority=20))
    m.tick()
    assert goal.state == G.ABORTED and goal.reason == G.R_UNKNOWN_ZONE


def test_stub_gate_blocks_motion_commands():
    from mentorpi.robot.stub_robot import StubRobot
    r = StubRobot(SharedState())
    r.set_cmd_vel_gate(False)
    r.publish_cmd_vel(0.2, 0.0, 0.5)
    assert r._cmd == (0.0, 0.0, 0.0)
    r.set_cmd_vel_gate(True)
    r.publish_cmd_vel(0.2, 0.0, 0.5)
    assert r._cmd[0] == 0.2


def test_geofence_ignored_in_reactive_mode(fast):
    from mentorpi.safety.safety_floor import SafetyFloor
    from mentorpi.state import Pose2D

    class FarRobot(LidarRobot):
        gate = True
        def pose(self): return Pose2D(100.0, 100.0, 0.0)       # far outside the placeholder fence
        def register_lidar_callback(self, cb): pass
        def set_cmd_vel_gate(self, allow): self.gate = allow
        def emergency_stop_publish(self): self.cmds.append((0.0, 0.0, 0.0))

    robot = FarRobot()
    sf = SafetyFloor(robot, SharedState())
    sf.on_scan(robot.lidar())
    assert not sf.is_stopped()
