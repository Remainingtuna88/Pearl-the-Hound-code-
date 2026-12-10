"""
Reactive (no-map) executors — used when config.NAV_MODE == "reactive".

For an unfamiliar room with no SLAM map: no Nav2, no zones, no geofence. The
robot moves with SHORT, SLOW, TIMED velocity commands and STOPS TO LOOK between
moves. Stop-and-look is deliberate: the VLM answers every ~1.5 s or slower, so
a bearing is only trustworthy for a frame captured while the robot was still.

    explore_until_found  ReactiveExplore   turn a step, stop, look; after a full
                                           turn with no sighting, creep forward
                                           (bounded per target); repeat until the
                                           target is seen or the goal's TTL ends
    approach_target      ReactiveApproach  look -> turn toward bearing (if off
                                           centre) or drive a short step -> look;
                                           succeed when the lidar range at the
                                           bearing <= standoff
    reposition_for_      ReactiveRetreat   turn away from the target, back off up
      concealment                          to REACTIVE_RETREAT_M (honest label:
                                           "retreat", there is no map of cover)
    navigate_to_zone     ReactiveNoZones   aborts at once: zones need a map

Safety (unchanged and still in charge):
  * the safety floor's lidar stop and lidar-timeout stop apply to every move;
    Ros2Robot.publish_cmd_vel drops non-zero commands while the floor's gate is
    closed, and the floor aborts chassis goals when it stops;
  * forward moves additionally stop early below REACTIVE_STOP_EARLY_M;
  * only forward (vx >= 0) is ever commanded — there is no rear sensing;
  * every move ends with an explicit zero command, and cancel() sends zero.

Turns are open-loop (duration = angle / speed). That is fine because every
turn is followed by a fresh look, which corrects any error.

TURN-ONLY MODE (2026-10-22, the "watch me walk around the table" demo)
Switched on per run with the environment variable MENTORPI_TURN_ONLY=1, so
config.py is not touched. The car NEVER drives forward; it only turns on the
spot (mecanum only: an ackermann car can't turn without driving):
    approach_target  becomes "watch": turn to keep facing the target while it
                     is seen; never "arrives", so it keeps watching. If the
                     target is missed twice in a row, turn in the direction it
                     was last moving and look again (up to about a full turn),
                     then give up (target_lost) and let the planner search.
                     Each sighting refreshes the goal's TTL.
    explore          turns and looks only (no creeping forward).
    hide (retreat)   turns away only (no backing off).
"""
from __future__ import annotations

import math
import os
import time
from typing import Optional

from .. import config
from ..logging_setup import get_logger, log_event
from ..state import VisionResult
from . import goal as G
from .executors import ExecContext, Executor, Terminal

log = get_logger(__name__)


def no_safety() -> bool:
    """MENTORPI_NO_SAFETY=1 (added 2026-12-04 at the owner's explicit request): driving
    ignores the lidar completely -- no lane check, no stop-early, no clearance checks.
    Approach decides "arrived" from the CAMERA instead (see NO_SAFETY_ARRIVE_BOX_WIDTH)."""
    return os.environ.get("MENTORPI_NO_SAFETY", "0") == "1"


#: No-safety approach: stop when the target's box is at least this fraction of the
#: picture wide. A person (~0.45 m wide) in this camera (~65 deg wide) fills about
#: 0.45 / (1.27 x distance): 0.25 is about 1.4 m away, 0.12 about 3 m.
NO_SAFETY_ARRIVE_BOX_WIDTH: float = 0.25


def turn_only() -> bool:
    """True when MENTORPI_TURN_ONLY=1: never drive forward, only turn in place.
    Read on every call so a test (or a restart) can change it."""
    return os.environ.get("MENTORPI_TURN_ONLY", "0") == "1"


#: Turn-only watch settings (kept here, not in config.py, so config.py on the
#: robot is never touched).
#: After losing the target, turn this far toward where it was heading, then look.
#: The camera sees about +-32 deg, so a lost target is beyond 32 deg; 45 deg
#: steps still overlap the view.
TURN_ONLY_LOST_STEP_DEG: float = 45.0
#: How many of those turns before giving up (8 x 45 = 360 deg, a full turn).
TURN_ONLY_LOST_TURNS: int = 8
#: Aim ahead of a moving target: guess of the time from the end of a turn to the
#: next camera frame the vision model checks (settle 0.4 s + waiting for the
#: next check, ~0.75 s on average).
TURN_ONLY_NEXT_LOOK_S: float = 1.2
#: Only aim ahead if the target circles us at least this fast (deg/s); slower
#: is treated as standing still (noise).
TURN_ONLY_MIN_RATE_DEG_S: float = 1.5
#: Never aim further ahead than this.
TURN_ONLY_MAX_LEAD_DEG: float = 30.0

# Search progress per target (keyed by when the target was set). It survives
# from one explore goal to the next, because explore goals are often cut short
# (safety stops, TTL, preemption): without this the robot would restart its
# turn from zero every time, never finish a revolution and never creep.
#   used_m     — creep distance used (bounded, so the robot stays near its start)
#   turned_deg — degrees turned since the last creep
_creep_budget: dict[str, float] = {"key": -1.0, "used_m": 0.0, "turned_deg": 0.0}


def _progress(ctx: ExecContext) -> dict[str, float]:
    key = ctx.state.target_set_at() or 0.0
    if _creep_budget["key"] != key:
        _creep_budget.update({"key": key, "used_m": 0.0, "turned_deg": 0.0})
    return _creep_budget


def _creep_used(ctx: ExecContext) -> float:
    return _progress(ctx)["used_m"]


def _add_creep(ctx: ExecContext, metres: float) -> None:
    _progress(ctx)["used_m"] += metres


def _min_forward(ctx: ExecContext) -> Optional[float]:
    lid = ctx.robot.lidar()
    return lid.min_forward if lid else None


#: Driving forward only needs the LANE the car drives through to be clear: this
#: many metres either side of its centre line (the MentorPi is about 0.2 m wide,
#: plus 0.1 m margin). Added 2026-12-04: the old check used the whole 60-degree
#: wedge, and in a hallway the walls are always inside that wedge (about 1 m away),
#: so the car decided it had "arrived" and never drove. The safety floor's hard stop
#: (anything within LIDAR_STOP_DISTANCE_M in the 60-degree wedge) is unchanged.
LANE_HALF_WIDTH_M: float = 0.20


def _lane_clearance(ctx: ExecContext) -> Optional[float]:
    """Distance ahead to the nearest lidar return inside the car's forward lane.
    None if there is no lidar data. Falls back to the wedge (min_forward) if the
    scan has no per-degree ranges."""
    lid = ctx.robot.lidar()
    if not lid:
        return None
    if not lid.ranges_by_deg:
        return lid.min_forward
    best: Optional[float] = None
    for deg, r in lid.ranges_by_deg.items():
        if abs(deg) >= 90:
            continue
        a = math.radians(deg)
        ahead, side = r * math.cos(a), r * math.sin(a)
        if abs(side) <= LANE_HALF_WIDTH_M and (best is None or ahead < best):
            best = ahead
    return best if best is not None else 12.0          # nothing in the lane: the lidar's range


def _range_at(ctx: ExecContext, bearing_deg: float) -> Optional[float]:
    """Lidar range in the direction of the target (nearest 1° bins), or None."""
    lid = ctx.robot.lidar()
    if not lid or not lid.ranges_by_deg:
        return None
    key = int(round(bearing_deg))
    for k in (key, key - 1, key + 1, key - 2, key + 2, key - 3, key + 3):
        if k in lid.ranges_by_deg:
            return lid.ranges_by_deg[k]
    return None


def _bearing(v: VisionResult) -> Optional[float]:
    if v.bearing_deg is not None:
        return float(v.bearing_deg)
    if v.bbox:
        return (0.5 - (v.bbox[0] + v.bbox[2]) / 2.0) * config.CAMERA_HFOV_DEG
    return None


class _ReactiveBase(Executor):
    """Phases: 'move' (publishing a timed command) and 'look' (stopped, waiting
    for a vision result from a frame captured after the stop)."""

    def __init__(self) -> None:
        self.phase = "look"
        self.cmd: tuple[float, float] = (0.0, 0.0)      # (vx, wz)
        self.move_start = 0.0
        self.move_until = 0.0
        self.move_kind = ""                             # "turn" | "forward"
        self.move_dist = 0.0                            # metres actually driven forward in the last move
        self.blocked = False                            # last forward move stopped early
        self.look_after = 0.0
        self.look_deadline = 0.0

    # ---------------------------------------------------------------- motion
    def _turn_cmd(self, ctx: ExecContext, angle_deg: float) -> Optional[tuple[float, float, float]]:
        """(vx, wz, duration) for a turn of angle_deg (+left), or None if an
        ackermann chassis has no room to turn."""
        angle = math.radians(angle_deg)
        wz = math.copysign(config.REACTIVE_TURN_SPEED_RAD_S, angle)
        dur = abs(angle) / config.REACTIVE_TURN_SPEED_RAD_S
        if config.CHASSIS_VARIANT == "ackermann":
            if turn_only():
                return None                              # ackermann can't turn without driving forward
            mf = _min_forward(ctx)
            if mf is None or mf < config.REACTIVE_ACKERMANN_TURN_CLEARANCE_M:
                return None
            return config.REACTIVE_ACKERMANN_TURN_SPEED_MPS, wz, dur
        return 0.0, wz, dur

    def _start_move(self, ctx: ExecContext, vx: float, wz: float, duration: float, kind: str) -> None:
        vx = max(0.0, vx)                                # never reverse: no rear sensing
        self.cmd = (vx, wz)
        self.move_start = time.time()
        self.move_until = self.move_start + max(0.05, duration)
        self.move_kind = kind
        self.move_dist = 0.0
        self.blocked = False
        self.phase = "move"
        ctx.robot.publish_cmd_vel(vx, 0.0, wz)
        ctx.goal.feedback.update({"phase": kind if kind == "forward" else "turning",
                                  "cmd": {"vx": round(vx, 2), "wz": round(wz, 2)}})

    def _start_turn(self, ctx: ExecContext, angle_deg: float) -> bool:
        t = self._turn_cmd(ctx, angle_deg)
        if t is None:
            return False
        vx, wz, dur = t
        self._start_move(ctx, vx, wz, dur, "turn")
        return True

    def _start_forward(self, ctx: ExecContext, metres: float) -> None:
        if turn_only():
            # Safety net: the callers already skip forward moves in turn-only
            # mode; if one ever slips through, stop and look instead of driving.
            log.warning("turn-only: forward move of %.2f m refused", metres)
            self._stop(ctx)
            self._begin_look()
            return
        self._start_move(ctx, config.REACTIVE_FORWARD_SPEED_MPS, 0.0, metres / config.REACTIVE_FORWARD_SPEED_MPS, "forward")

    def _stop(self, ctx: ExecContext) -> None:
        ctx.robot.publish_cmd_vel(0.0, 0.0, 0.0)
        self.cmd = (0.0, 0.0)

    def _begin_look(self, accept_recent_s: float = 0.0) -> None:
        now = time.time()
        self.phase = "look"
        self.look_after = now - accept_recent_s if accept_recent_s else now + config.REACTIVE_LOOK_SETTLE_S
        self.look_deadline = now + 25.0

    def _step_move(self, ctx: ExecContext) -> bool:
        """Advance a move. Returns True when the move has just finished."""
        now = time.time()
        early = False
        if self.cmd[0] > 0.0 and not no_safety():        # any forward component (incl. ackermann arcs)
            mf = _lane_clearance(ctx)
            if mf is None or mf < config.REACTIVE_STOP_EARLY_M:
                early = True
        if now >= self.move_until or early:
            self.move_dist = self.cmd[0] * (min(now, self.move_until) - self.move_start) if self.move_kind == "forward" else 0.0
            self._stop(ctx)
            self.blocked = early
            self._begin_look()
            return True
        ctx.robot.publish_cmd_vel(self.cmd[0], 0.0, self.cmd[1])   # keep the command stream alive
        return False

    def _fresh_vision(self, ctx: ExecContext) -> Optional[VisionResult]:
        v = ctx.state.vision()
        if v.frame_ts >= self.look_after and v.ts >= self.look_after:
            return v
        return None

    def cancel(self, ctx: ExecContext) -> None:
        self._stop(ctx)


# ---------------------------------------------------------------------------
class ReactiveExplore(_ReactiveBase):
    def __init__(self) -> None:
        super().__init__()
        self.turns = 0
        self.creeps = 0

    def start(self, ctx: ExecContext) -> None:
        mode = "reactive (no map, turn only)" if turn_only() else "reactive (no map)"
        ctx.goal.feedback.update({"mode": mode, "phase": "looking"})
        if turn_only():
            log_event(log, "reactive.turn_only", action="explore_until_found", note="search: turn only, no creeping")
        self._begin_look(accept_recent_s=1.5)            # target may already be in view

    def _next_move(self, ctx: ExecContext) -> Optional[Terminal]:
        prog = _progress(ctx)
        if prog["turned_deg"] < 360.0 - 1e-6:
            if self._start_turn(ctx, config.REACTIVE_SEARCH_STEP_DEG):
                prog["turned_deg"] += config.REACTIVE_SEARCH_STEP_DEG
                self.turns += 1
                return None
            return self._try_creep(ctx, after_blocked_turn=True)
        return self._try_creep(ctx)

    def _try_creep(self, ctx: ExecContext, after_blocked_turn: bool = False) -> Optional[Terminal]:
        # turn-only mode: no creep budget at all, so the car just keeps turning
        left = 0.0 if turn_only() else config.REACTIVE_MAX_CREEP_TOTAL_M - _creep_used(ctx)
        mf = _lane_clearance(ctx)
        if left >= 0.1 and (no_safety() or (mf is not None and mf >= config.REACTIVE_CREEP_CLEARANCE_M)):
            step = min(config.REACTIVE_CREEP_M, left)
            self._start_forward(ctx, step)
            _progress(ctx)["turned_deg"] = 0.0
            self.creeps += 1
            return None
        if after_blocked_turn:
            if turn_only():
                return G.ABORTED, G.R_PATH_BLOCKED, "turn-only mode needs a mecanum chassis (ackermann can't turn in place)"
            # ackermann with no room to turn AND no room/budget to creep: stuck.
            return G.ABORTED, G.R_PATH_BLOCKED, "reactive explore: no room to turn or creep (ackermann needs space ahead)"
        # differential/mecanum: just keep turning in place and looking
        _progress(ctx)["turned_deg"] = 0.0
        return self._next_move(ctx)

    def tick(self, ctx: ExecContext) -> Optional[Terminal]:
        ctx.goal.feedback.update({"turns": self.turns, "creeps": self.creeps,
                                  "creep_used_m": round(_creep_used(ctx), 2)})
        if self.phase == "move":
            kind = self.move_kind
            if self._step_move(ctx) and kind == "forward":
                _add_creep(ctx, self.move_dist)
            return None
        v = self._fresh_vision(ctx)
        if v is not None and v.match and v.confidence >= config.VISION_MATCH_CONFIDENCE_MIN:
            self._stop(ctx)
            return G.SUCCEEDED, G.R_TARGET_FOUND, f"match conf={v.confidence:.2f} after {self.turns} turns"
        if v is not None or time.time() > self.look_deadline:
            return self._next_move(ctx)
        return None


# ---------------------------------------------------------------------------
class ReactiveApproach(_ReactiveBase):
    def __init__(self) -> None:
        super().__init__()
        self.standoff = config.APPROACH_DEFAULT_STANDOFF_M
        self.steps = 0
        self.misses = 0
        self.last_dir = 1.0                              # turn-only: +1 = target last moving left, -1 = right
        self.heading = 0.0                               # turn-only: sum of our turns (deg, open-loop)
        self.prev: Optional[tuple[float, float]] = None  # turn-only: (time, direction) of the last sighting
        self.rate: Optional[float] = None                # turn-only: how fast the target circles us (deg/s)

    def start(self, ctx: ExecContext) -> None:
        self.standoff = float(ctx.goal.params.get("standoff_meters", config.APPROACH_DEFAULT_STANDOFF_M))
        mode = "reactive (no map): watch, turn only" if turn_only() else "reactive (no map)"
        ctx.goal.feedback.update({"mode": mode, "phase": "looking", "standoff_m": self.standoff})
        if turn_only():
            log_event(log, "reactive.turn_only", action="approach_target", note="watch: turn in place, never drive")
        # use the bearing of the sighting that triggered this goal as the first direction guess
        b = ctx.state.vision().bearing_deg
        if b:
            self.last_dir = math.copysign(1.0, b)
        self._begin_look(accept_recent_s=1.5)

    def tick(self, ctx: ExecContext) -> Optional[Terminal]:
        if self.phase == "move":
            self._step_move(ctx)
            return None
        v = self._fresh_vision(ctx)
        if v is not None and turn_only() and v.source == "tracker":
            # Turn-only watches the target while the CAR turns, and the cheap
            # tracker's box is unreliable right after a turn (in simulation it
            # reported the wrong side and stuck on old positions). Wait for the
            # vision model's own answer instead.
            v = None
        if v is None:
            if time.time() > self.look_deadline:
                return G.ABORTED, G.R_TARGET_LOST, "no fresh vision answer while approaching"
            return None
        if turn_only():
            return self._watch(ctx, v)
        if not v.match:
            if v.ok:
                self.misses += 1
            if self.misses >= 2:
                return G.ABORTED, G.R_TARGET_LOST, "target not seen on two looks"
            self._begin_look()
            return None
        self.misses = 0
        self.steps += 1
        if self.steps > config.REACTIVE_APPROACH_MAX_STEPS:
            return G.ABORTED, G.R_UNREACHABLE, f"no arrival after {config.REACTIVE_APPROACH_MAX_STEPS} steps"

        b = _bearing(v)
        if b is None:
            self._begin_look()
            return None
        if no_safety():
            return self._approach_no_safety(ctx, v, b)
        rng = _range_at(ctx, b)
        mf = _lane_clearance(ctx)
        ctx.goal.feedback.update({"bearing_deg": round(b, 1),
                                  "range_est_m": None if rng is None else round(rng, 2),
                                  "distance_remaining_m": None if rng is None else round(max(0.0, rng - self.standoff), 2),
                                  "steps": self.steps})
        if rng is not None and rng <= self.standoff + 0.1:
            return G.SUCCEEDED, G.R_SUCCEEDED, f"within standoff ({rng:.2f} m)"

        if abs(b) > config.REACTIVE_ALIGN_TOL_DEG:
            turn = math.copysign(min(abs(b), config.REACTIVE_MAX_TURN_DEG), b)
            if not self._start_turn(ctx, turn):
                return G.ABORTED, G.R_PATH_BLOCKED, "no room ahead to steer toward the target (ackermann)"
            return None

        # aligned: drive a short step
        if mf is not None and mf <= max(self.standoff + 0.1, config.REACTIVE_STOP_EARLY_M):
            if mf <= self.standoff + 0.1:
                return G.SUCCEEDED, G.R_SUCCEEDED, f"something {mf:.2f} m ahead while aligned with target"
            return G.ABORTED, G.R_PATH_BLOCKED, f"obstacle {mf:.2f} m ahead"
        step = config.REACTIVE_APPROACH_STEP_M
        if rng is not None:
            step = min(step, rng - self.standoff)
        if mf is not None:
            step = min(step, mf - config.REACTIVE_STOP_EARLY_M)
        if step < 0.05:
            return G.SUCCEEDED, G.R_SUCCEEDED, "close enough"
        self._start_forward(ctx, step)
        return None

    def _approach_no_safety(self, ctx: ExecContext, v: VisionResult, b: float) -> Optional[Terminal]:
        """No-safety approach: the lidar is ignored. Turn to face the target, then
        drive a full step; "arrived" when its camera box is wide enough (close)."""
        width = (v.bbox[2] - v.bbox[0]) if v.bbox else 0.0
        ctx.goal.feedback.update({"bearing_deg": round(b, 1), "box_width": round(width, 2),
                                  "steps": self.steps, "mode": "reactive (no map): NO SAFETY"})
        if width >= NO_SAFETY_ARRIVE_BOX_WIDTH:
            return G.SUCCEEDED, G.R_SUCCEEDED, f"no-safety: target box {width:.2f} wide (close)"
        if abs(b) > config.REACTIVE_ALIGN_TOL_DEG:
            turn = math.copysign(min(abs(b), config.REACTIVE_MAX_TURN_DEG), b)
            if not self._start_turn(ctx, turn):
                return G.ABORTED, G.R_PATH_BLOCKED, "no room to steer (ackermann)"
            return None
        self._start_forward(ctx, config.REACTIVE_APPROACH_STEP_M)
        return None

    def _watch(self, ctx: ExecContext, v: VisionResult) -> Optional[Terminal]:
        """Turn-only mode: keep facing the target; never drive, never 'arrive'."""
        seen = v.match and v.confidence >= config.VISION_MATCH_CONFIDENCE_MIN
        if not seen:
            if not v.ok:                                 # model error: no evidence either way
                self._begin_look()
                return None
            self.misses += 1
            if self.misses == 1:                         # one "no" can be a model mistake: look again
                self._begin_look()
                return None
            turns = self.misses - 1
            if turns > TURN_ONLY_LOST_TURNS:
                return G.ABORTED, G.R_TARGET_LOST, \
                    f"turn-only: not seen after turning {TURN_ONLY_LOST_TURNS * TURN_ONLY_LOST_STEP_DEG:.0f} deg"
            # they were walking that way: turn after them, then look
            ctx.goal.feedback.update({"phase": "turning to find target", "lost_turns": turns})
            if not self._watch_turn(ctx, math.copysign(TURN_ONLY_LOST_STEP_DEG, self.last_dir)):
                return G.ABORTED, G.R_PATH_BLOCKED, "turn-only mode needs a mecanum chassis (ackermann can't turn in place)"
            return None

        self.misses = 0
        self.steps += 1
        # TTL counts from the evidence: while we keep seeing the target, keep the goal alive
        ctx.goal.evidence_ts = max(ctx.goal.evidence_ts, v.ts)
        b = _bearing(v)
        if b is None:
            self._begin_look()
            return None

        # Where is the target heading? Its direction "in the room" is our own
        # (open-loop) heading plus the bearing. Two sightings give a turning
        # rate in deg/s, i.e. how fast the person is walking around us.
        t = v.frame_ts or v.ts
        world = self.heading + b
        if self.prev is not None and 0.3 < t - self.prev[0] < 10.0:
            r = (world - self.prev[1]) / (t - self.prev[0])
            self.rate = r if self.rate is None else 0.5 * (self.rate + r)
        else:
            self.rate = None
        self.prev = (t, world)

        # Aim where they will be at the next look, not where they were when
        # this (already old) frame was taken. Only when they're clearly moving.
        aim = b
        lead = 0.0
        if self.rate is not None and abs(self.rate) >= TURN_ONLY_MIN_RATE_DEG_S:
            turn_speed = math.degrees(config.REACTIVE_TURN_SPEED_RAD_S)
            ahead = (time.time() - t) + TURN_ONLY_NEXT_LOOK_S     # frame age + time until the next frame
            lead = self.rate * ahead
            lead += self.rate * abs(b + lead) / turn_speed        # they keep walking while we turn
            lead = max(-TURN_ONLY_MAX_LEAD_DEG, min(TURN_ONLY_MAX_LEAD_DEG, lead))
            aim = b + lead
            self.last_dir = math.copysign(1.0, self.rate)
        elif abs(b) > config.REACTIVE_ALIGN_TOL_DEG:
            self.last_dir = math.copysign(1.0, b)
        ctx.goal.feedback.update({"bearing_deg": round(b, 1), "steps": self.steps, "phase": "watching",
                                  "walk_rate_deg_s": None if self.rate is None else round(self.rate, 1),
                                  "lead_deg": round(lead, 1)})
        if abs(aim) > config.REACTIVE_ALIGN_TOL_DEG:
            turn = math.copysign(min(abs(aim), config.REACTIVE_MAX_TURN_DEG), aim)
            if not self._watch_turn(ctx, turn):
                return G.ABORTED, G.R_PATH_BLOCKED, "turn-only mode needs a mecanum chassis (ackermann can't turn in place)"
            return None
        # facing the target: stay put and look again
        self._begin_look()
        return None

    def _watch_turn(self, ctx: ExecContext, angle_deg: float) -> bool:
        """Start a turn and remember it in our open-loop heading estimate."""
        if not self._start_turn(ctx, angle_deg):
            return False
        self.heading += angle_deg
        return True


# ---------------------------------------------------------------------------
class ReactiveRetreat(_ReactiveBase):
    """'Hide' without a map: turn so the target is behind, then back off."""

    def __init__(self) -> None:
        super().__init__()
        self.turns_left: list[float] = []
        self.drive_left = config.REACTIVE_RETREAT_M
        self.note = ""

    def start(self, ctx: ExecContext) -> None:
        s = ctx.state.last_sighting() or {}
        b = s.get("bearing_deg")
        if b is None:
            b = ctx.state.vision().bearing_deg
        b = float(b or 0.0)
        away = math.degrees(math.atan2(math.sin(math.radians(b + 180.0)), math.cos(math.radians(b + 180.0))))
        # split into segments of at most REACTIVE_MAX_TURN_DEG
        n = max(1, int(math.ceil(abs(away) / config.REACTIVE_MAX_TURN_DEG)))
        self.turns_left = [away / n] * n
        if turn_only():
            self.drive_left = 0.0                        # turn away only; never drive
            self.note = "turn-only mode: turned away, did not back off"
        ctx.goal.feedback.update({"mode": "reactive (no map): retreat" + (", turn only" if turn_only() else ""),
                                  "turn_away_deg": round(away, 0), "concealment_point": None})
        self.phase = "plan"

    def _plan(self, ctx: ExecContext) -> Optional[Terminal]:
        if self.turns_left:
            if self._start_turn(ctx, self.turns_left[0]):
                self.turns_left.pop(0)
                return None
            self.note = "no room to turn away (ackermann)"
            self.turns_left = []
        if self.drive_left >= 0.1 and not self.blocked:
            mf = _lane_clearance(ctx)
            if no_safety() or (mf is not None and mf >= config.REACTIVE_CREEP_CLEARANCE_M):
                step = min(0.4, self.drive_left)
                self._start_forward(ctx, step)
                self.drive_left -= step
                return None
            self.note = self.note or "no room to back off further"
        self._stop(ctx)
        backed = 0.0 if turn_only() else config.REACTIVE_RETREAT_M - max(0.0, self.drive_left)
        return G.SUCCEEDED, G.R_SUCCEEDED, f"retreated {backed:.1f} m" + (f"; {self.note}" if self.note else "")

    def tick(self, ctx: ExecContext) -> Optional[Terminal]:
        if self.phase == "move":
            if self._step_move(ctx):
                self.phase = "plan"
            return None
        return self._plan(ctx)


# ---------------------------------------------------------------------------
class ReactiveNoZones(Executor):
    def tick(self, ctx: ExecContext) -> Optional[Terminal]:
        return G.ABORTED, G.R_UNKNOWN_ZONE, "navigate_to_zone needs a map; NAV_MODE is 'reactive'"


REACTIVE_EXECUTORS: dict[str, type[Executor]] = {
    "navigate_to_zone": ReactiveNoZones,
    "explore_until_found": ReactiveExplore,
    "approach_target": ReactiveApproach,
    "reposition_for_concealment": ReactiveRetreat,
}
