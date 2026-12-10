"""The fine-tuned planner adapter (MENTORPI_PLANNER=ft). Added 2026-12-03.

The key check: for realistic robot contexts, the answer the model was TRAINED to give
(planner_ft.rules on the short state this adapter builds) equals what the robot's own
RulePlanner decides. If that holds, a model that learned rules() behaves like the
RulePlanner on the robot.
"""
import random

from mentorpi import app, config
from mentorpi.planner import planner_ft
from mentorpi.planner.ft_planner_client import FtPlannerClient, short_state_for, UNKNOWN_BATTERY_PCT
from mentorpi.planner.rule_planner import RulePlanner

ACTIONS = ["explore_until_found", "approach_target", "reposition_for_concealment",
           "hold_position", "scan_with_camera"]
STATES = ["SUCCEEDED", "ABORTED", "CANCELED", "REJECTED"]


def random_context(rng):
    """A context shaped exactly like PlannerLoop.build_context() on the robot."""
    seen = rng.random() < 0.5
    near = rng.random() < 0.5                      # half the numbers near the thresholds
    bat = rng.choice([None, round(rng.uniform(17, 23) if near else rng.uniform(0, 100))])
    age = None if (not seen and rng.random() < 0.3) else (
        round(rng.uniform(0, 1), 1) if seen else round(rng.uniform(17, 23) if near else rng.uniform(0, 60), 1))
    active = [{"action": a, "params": {}, "priority": 20, "elapsed_s": 1.0, "pct": None, "dist_m": None}
              for a in rng.sample(ACTIONS, rng.choice([0, 0, 1, 2]))]
    recent = [{"action": rng.choice(ACTIONS), "state": rng.choice(STATES), "reason": "x"}
              for _ in range(rng.choice([0, 1, 3]))]
    zones = ["zone_a", "zone_b", "zone_c", "zone_d"]
    return {
        "target": "person in a red shirt", "mission": "TRACKING" if seen else "SEARCHING",
        "vision": {"match": seen, "conf": 0.9 if seen else 0.1,
                   "bearing_deg": round(rng.uniform(-40, 40), 1) if seen else None},
        "last_sighting_age_s": age,
        "zones_searched": [], "zones_unsearched": zones[:rng.choice([0, 1, 4])],
        "battery_pct": bat, "recall": False, "safety_stop": False,
        "behavior": rng.choice(["follow", "conceal"]), "concealed": rng.random() < 0.3,
        "goals": {"active": active, "pending": 0, "recent": recent},
    }


def same(rule_calls, ft_calls):
    if len(rule_calls) != len(ft_calls):
        return False
    for a, b in zip(rule_calls, ft_calls):
        if a.name != b["name"] or a.priority != b["priority"]:
            return False
        for k, v in a.arguments.items():
            tol = 0.5 if k == "pan_deg" else 1e-9   # the short state rounds the bearing to whole degrees
            if abs(float(v) - float(b["arguments"][k])) > tol:
                return False
    return True


def test_trained_answer_matches_rule_planner_on_robot_contexts():
    rng = random.Random(42)
    for _ in range(2000):
        ctx = random_context(rng)
        assert same(RulePlanner._decide(ctx), planner_ft.rules(short_state_for(ctx))), ctx


def test_goal_entries_use_the_backend_field_names():
    ctx = random_context(random.Random(1))
    ctx["goals"] = {"active": [{"action": "scan_with_camera"}], "pending": 0,
                    "recent": [{"action": "approach_target", "state": "SUCCEEDED", "reason": "succeeded"}]}
    s = short_state_for(ctx)
    assert s["running"] == ["scan_with_camera"]
    assert s["last_goal"] == "approach_target SUCCEEDED"


def test_unknown_battery_is_not_low():
    ctx = random_context(random.Random(2)); ctx["battery_pct"] = None
    assert short_state_for(ctx)["battery_pct"] == UNKNOWN_BATTERY_PCT


def test_short_state_text_matches_training_order():
    ctx = random_context(random.Random(3))
    keys = list(short_state_for(ctx).keys())
    assert keys == ["battery_pct", "seen", "bearing_deg", "last_seen_s", "behavior", "concealed",
                    "zones_left", "running", "last_goal"]


class FakeResponse:
    def __init__(self, content, status=200):
        self.status_code = status
        self._content = content
        self.text = content or ""
    def json(self):
        return {"choices": [{"message": {"content": self._content}}]}


class FakeSession:
    def __init__(self, content, status=200):
        self.content, self.status, self.bodies = content, status, []
    def post(self, url, json=None, timeout=None):
        self.bodies.append(json)
        return FakeResponse(self.content, self.status)


def test_decide_sends_the_training_request_and_returns_valid_calls():
    ctx = random_context(random.Random(4))
    ctx.update({"vision": {"match": True, "conf": 0.9, "bearing_deg": 12.0}, "last_sighting_age_s": 0.5,
                "behavior": "follow", "concealed": False, "battery_pct": None,
                "goals": {"active": [], "pending": 0, "recent": []}})
    expected = planner_ft.rules(short_state_for(ctx))
    c = FtPlannerClient()
    c._session = FakeSession(planner_ft.answer_text(expected))
    d = c.decide(ctx)
    assert d.ok and [(x.name, x.arguments, x.priority) for x in d.calls] == \
        [(e["name"], e["arguments"], e["priority"]) for e in expected]
    body = c._session.bodies[0]
    assert body["messages"][0]["content"] == planner_ft.PROMPT
    assert body["messages"][1]["content"] == planner_ft.state_text(short_state_for(ctx))
    assert body["response_format"]["json_schema"]["schema"] == planner_ft.SCHEMA


def test_every_trained_answer_passes_the_backend_validator():
    # one of each answer the model can give, through the same validator the robot uses
    from mentorpi.planner.planner_client import parse_planner_output
    answers = [[{"name": "explore_until_found", "arguments": {"ttl_seconds": 180}, "priority": 20}],
               [{"name": "approach_target", "arguments": {"standoff_meters": 1.5}, "priority": 60}],
               [{"name": "reposition_for_concealment", "arguments": {}, "priority": 70}],
               [{"name": "hold_position", "arguments": {"seconds": 5}, "priority": 30}],
               [{"name": "scan_with_camera", "arguments": {"pan_deg": -90}, "priority": 40}],
               []]
    for a in answers:
        calls, dropped, fatal = parse_planner_output(planner_ft.answer_text(a))
        assert fatal is None and not dropped and len(calls) == len(a)


def test_server_problems_never_raise():
    c = FtPlannerClient()
    c._session = FakeSession("", status=500)
    assert c.decide(random_context(random.Random(5))).ok is False
    c._session = FakeSession("not json at all")
    assert c.decide(random_context(random.Random(6))).ok is False


def test_backend_setting_selects_ft(monkeypatch):
    monkeypatch.setattr(config, "PLANNER_BACKEND", "ft")
    assert isinstance(app._make_decider(), FtPlannerClient)
