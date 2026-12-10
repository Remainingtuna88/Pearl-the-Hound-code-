"""Driving forward checks only the car's own lane (added 2026-12-04, after the car
refused to drive down a hallway because the walls were inside the 60-degree wedge)."""
import math

from mentorpi import config
from mentorpi.actions import goal as G
from mentorpi.actions import reactive as R

from test_reactive import fast, LidarRobot, ctx_for, see, run  # noqa: F401  (fast is a fixture)


def hallway(half_width=0.5, ahead=None):
    """Per-degree ranges for a straight hallway; optional obstacle (or person) straight ahead."""
    bins = {}
    for d in range(-89, 90):
        a = math.radians(d)
        if d != 0 and abs(math.sin(a)) > 1e-6:
            bins[d] = min(half_width / abs(math.sin(a)), 12.0)
    if ahead is not None:
        for d in range(-3, 4):
            bins[d] = min(bins.get(d, 99.0), ahead / math.cos(math.radians(d)))
    wedge = min(r for d, r in bins.items() if abs(d) <= config.LIDAR_STOP_ARC_DEG)
    return bins, wedge


def test_hallway_walls_do_not_block_the_lane(fast):
    bins, wedge = hallway(0.5, ahead=3.0)
    assert wedge < 1.6                                   # the old rule: "something 1 m ahead" -> stop
    robot = LidarRobot(min_forward=None, bins=bins)      # walls only in the per-degree ranges, like a real scan
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    assert R._lane_clearance(c) > 2.9


def test_approach_drives_down_a_hallway(fast):
    bins, wedge = hallway(0.5, ahead=3.0)                # person 3 m straight ahead
    robot = LidarRobot(min_forward=wedge, bins=bins)
    robot.min_forward = None                             # keep the walls only in the per-degree ranges
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0)
    term = ex.tick(c)
    assert term is None and robot.cmds and robot.cmds[0][0] > 0      # drives forward


def test_obstacle_in_the_lane_still_stops_it(fast):
    bins, _ = hallway(0.5, ahead=1.0)                    # something 1 m ahead in the lane
    robot = LidarRobot(min_forward=None, bins=bins)
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    ex = R.ReactiveApproach(); ex.start(c)
    see(c.state, 0.0)
    term = ex.tick(c)
    assert term is not None and not any(vx > 0 for vx, _, _ in robot.cmds)


def test_object_beside_the_lane_is_ignored(fast):
    robot = LidarRobot(min_forward=None, bins={0: 3.0, 25: 0.6})   # 0.6 m away but 0.25 m to the side
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, robot)
    assert R._lane_clearance(c) > 2.9


def test_no_lidar_means_no_clearance(fast):
    class NoLidar(LidarRobot):
        def lidar(self):
            return None
    c = ctx_for("approach_target", {"standoff_meters": 1.5}, NoLidar())
    assert R._lane_clearance(c) is None
