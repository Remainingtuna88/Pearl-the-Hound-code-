"""MENTORPI_NO_SAFETY=1 (added 2026-12-04 at the owner's request): nothing stops forward driving."""
import time

import pytest

from mentorpi.actions import goal as G
from mentorpi.actions import reactive as R
from mentorpi.robot.interface import LidarSummary
from mentorpi.safety.safety_floor import SafetyFloor
from mentorpi.state import SharedState, VisionResult

from test_reactive import fast, LidarRobot, ctx_for, see, run  # noqa: F401  (fast is a fixture)


class FloorRobot:
    def __init__(self):
        self.gate, self.stops = True, 0
    def register_lidar_callback(self, cb):
        pass
    def set_cmd_vel_gate(self, allow):
        self.gate = allow
    def emergency_stop_publish(self):
        self.stops += 1
    def pose(self):
        return None


@pytest.fixture
def unsafe(fast, monkeypatch):
    monkeypatch.setenv("MENTORPI_NO_SAFETY", "1")


def test_floor_never_stops_when_disabled(monkeypatch):
    monkeypatch.setenv("MENTORPI_NO_SAFETY", "1")
    robot = FloorRobot(); floor = SafetyFloor(robot, SharedState())
    floor.on_scan(LidarSummary(ts=time.time(), min_forward=0.05, ranges_by_deg={0: 0.05}))
    assert not floor.is_stopped() and robot.gate and robot.stops == 0
    floor._last_scan_ts = 0.0; floor._evaluate()          # no lidar for ages
    assert not floor.is_stopped() and robot.gate


def test_floor_still_stops_normally(monkeypatch):
    monkeypatch.delenv("MENTORPI_NO_SAFETY", raising=False)
    robot = FloorRobot(); floor = SafetyFloor(robot, SharedState())
    floor.on_scan(LidarSummary(ts=time.time(), min_forward=0.05, ranges_by_deg={0: 0.05}))
    assert floor.is_stopped() and not robot.gate


def test_approach_drives_even_with_something_close_ahead(unsafe):
    robot = LidarRobot(min_forward=0.2, bins={0: 0.2})   # 20 cm ahead: normally "arrived"/blocked
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0)                                     # box 0.2 wide = still far
    assert ex.tick(c) is None and robot.cmds[0][0] > 0


def test_forward_move_is_not_cut_short(unsafe):
    robot = LidarRobot(min_forward=0.1, bins={0: 0.1})
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0); ex.tick(c)
    assert ex.phase == "move" and ex._step_move(c) is False   # keeps driving


def test_arrives_when_the_box_is_wide(unsafe):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    t = time.time() + 0.001
    c.state.set_vision(VisionResult(match=True, confidence=0.9, bbox=[0.35, 0.2, 0.65, 0.9],
                                    ts=t, frame_ts=t, ok=True, bearing_deg=0.0))
    term = ex.tick(c)
    assert term and term[0] == G.SUCCEEDED and "no-safety" in term[2]


def test_turns_toward_target_first(unsafe):
    c = ctx_for("approach_target", {"standoff_meters": 1.5})
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 30.0); ex.tick(c)
    vx, _, wz = c.robot.cmds[0]
    assert vx == 0 and wz > 0


def test_search_creeps_without_clearance(unsafe, monkeypatch):
    robot = LidarRobot(min_forward=0.3, bins={0: 0.3})
    c = ctx_for("explore_until_found", {"ttl_seconds": 60}, robot)
    ex = R.ReactiveExplore(); ex.start(c)
    run(ex, c, 1.0, each=lambda: see(c.state, None, match=False))
    assert ex.creeps >= 1
