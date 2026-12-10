"""RulePlanner: the deterministic demo planner. Same scenarios the LLM prompts
were scored on (searching / seen+follow / seen+conceal) plus edge cases."""
from mentorpi import config
from mentorpi.planner.rule_planner import RulePlanner


def ctx(**kw):
    base = {"vision": {"match": False, "conf": 0.1, "bearing_deg": None},
            "last_sighting_age_s": None, "zones_unsearched": ["zone_a", "zone_b"],
            "battery_pct": 80, "behavior": "follow", "concealed": False,
            "goals": {"active": [], "pending": 0, "recent": []}}
    base.update(kw)
    return base


def names(d):
    return [c.name for c in d.calls]


P = RulePlanner()


def test_interface():
    d = P.decide(ctx())
    assert d.ok and d.prompt_version == "rules" and P.healthy()


def test_searching_explores():
    d = P.decide(ctx())
    assert names(d) == ["explore_until_found"] and d.calls[0].priority == 20
    assert d.calls[0].arguments == {"ttl_seconds": 180}


def test_seen_follow_approaches():
    d = P.decide(ctx(vision={"match": True, "conf": 0.9, "bearing_deg": 12}, last_sighting_age_s=0.5))
    assert names(d) == ["approach_target"] and d.calls[0].arguments == {"standoff_meters": 1.5}


def test_seen_conceal_hides():
    d = P.decide(ctx(vision={"match": True, "bearing_deg": -5}, behavior="conceal"))
    assert names(d) == ["reposition_for_concealment"] and d.calls[0].priority == 60


def test_concealed_watches_from_cover():
    d = P.decide(ctx(vision={"match": True}, behavior="conceal", concealed=True))
    assert names(d) == ["hold_position"]


def test_low_battery_overrides_everything():
    d = P.decide(ctx(battery_pct=15, vision={"match": True}))
    assert names(d) == ["reposition_for_concealment"] and d.calls[0].priority == 70
    assert P.decide(ctx(battery_pct=15, concealed=True)).calls == []


def test_recent_sighting_scans_toward_bearing():
    d = P.decide(ctx(vision={"match": False, "bearing_deg": 150}, last_sighting_age_s=5))
    assert names(d) == ["scan_with_camera"] and d.calls[0].arguments == {"pan_deg": 90.0}


def test_no_duplicate_goals():
    running = {"active": [{"action": "explore_until_found"}], "pending": 0, "recent": []}
    assert P.decide(ctx(goals=running)).calls == []
    approaching = {"active": [{"action": "approach_target"}], "pending": 0, "recent": []}
    assert P.decide(ctx(vision={"match": True}, goals=approaching)).calls == []


def test_arrived_holds_instead_of_churning():
    arrived = {"active": [], "pending": 0,
               "recent": [{"action": "approach_target", "state": "SUCCEEDED", "reason": None}]}
    assert names(P.decide(ctx(vision={"match": True}, goals=arrived))) == ["hold_position"]


def test_all_searched_holds():
    assert names(P.decide(ctx(zones_unsearched=[]))) == ["hold_position"]


def test_priorities_inside_planner_band():
    for c in [ctx(), ctx(battery_pct=10), ctx(vision={"match": True}),
              ctx(last_sighting_age_s=3), ctx(zones_unsearched=[])]:
        for call in P.decide(c).calls:
            assert config.PRIORITY_PLANNER_MIN <= call.priority <= config.PRIORITY_PLANNER_MAX


def test_backend_setting():
    assert config.PLANNER_BACKEND in ("rules", "llm")
    from mentorpi.app import _make_decider
    assert isinstance(_make_decider(), RulePlanner) == (config.PLANNER_BACKEND == "rules")
