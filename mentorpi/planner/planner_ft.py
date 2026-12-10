"""planner_ft.py: everything the fine-tuned planner model needs, in one file.

The training notebook and the robot use this same file, so the model always gets exactly
the input it was trained on. Don't edit it, except goal_name() and goal_status(): those two
only read the robot's goal entries, and may be fixed to match the backend's format.
Anything else changed here means the model has to be retrained.

On the robot:  body = make_request(to_short_state(context))  ->  POST to llama-server's
/v1/chat/completions. The answer is {"tool_calls":[{"name","arguments","priority"}]}.
"""
import json
import math

PROMPT = "MentorPi planner. Read the state JSON and reply with the tool calls."
MAX_TOKENS = 160

# The answer format. llama-server forces the model's output to match it.
_ARGS = {
    "explore_until_found": {"ttl_seconds": {"type": "integer", "minimum": 10, "maximum": 900}},
    "approach_target": {"standoff_meters": {"type": "number", "minimum": 0.5, "maximum": 5.0}},
    "reposition_for_concealment": {},
    "hold_position": {"seconds": {"type": "integer", "minimum": 1, "maximum": 120}},
    "scan_with_camera": {"pan_deg": {"type": "integer", "minimum": -90, "maximum": 90}},
}
SCHEMA = {
    "type": "object",
    "properties": {"tool_calls": {"type": "array", "maxItems": 2, "items": {"anyOf": [
        {"type": "object",
         "properties": {"name": {"const": name},
                        "arguments": {"type": "object", "properties": args,
                                      "required": list(args), "additionalProperties": False},
                        "priority": {"type": "integer", "minimum": 0, "maximum": 79}},
         "required": ["name", "arguments", "priority"], "additionalProperties": False}
        for name, args in _ARGS.items()]}}},
    "required": ["tool_calls"], "additionalProperties": False,
}


def to_short_state(context):
    """The robot's planner context -> the short state the model reads.
    Only the fields the rules use. Numbers are rounded DOWN so a threshold like
    'battery below 20' gives the same answer before and after (19.9 -> 19, never 20)."""
    vision = context.get("vision") or {}
    goals = context.get("goals") or {}
    recent = goals.get("recent") or []
    bearing = vision.get("bearing_deg")
    age = context.get("last_sighting_age_s")
    return {
        "battery_pct": math.floor(context["battery_pct"]),
        "seen": bool(vision.get("match")),
        "bearing_deg": None if bearing is None else round(bearing),
        "last_seen_s": None if age is None else math.floor(age * 10) / 10,
        "behavior": context.get("behavior", "follow"),
        "concealed": bool(context.get("concealed")),
        "zones_left": len(context.get("zones_unsearched") or []),
        "running": [goal_name(g) for g in goals.get("active") or []],
        "last_goal": f"{goal_name(recent[0])} {goal_status(recent[0])}" if recent else None,
    }


def goal_name(goal):
    """The action name of an entry in goals.active / goals.recent.
    The MentorPi backend (actions/manager.py planner_view) calls it "action"."""
    return goal.get("name") or goal.get("action")


def goal_status(goal):
    """The lifecycle state (SUCCEEDED, ABORTED, ...) of an entry in goals.recent.
    The MentorPi backend (actions/registry.py recent_outcomes) calls it "state"."""
    return goal.get("state") or goal.get("status")


def state_text(short_state):
    """The exact text the model reads: compact JSON, keys in a fixed order."""
    return json.dumps(short_state, separators=(",", ":"))


def make_request(short_state):
    """The request body for llama-server's /v1/chat/completions."""
    return {
        "messages": [{"role": "system", "content": PROMPT},
                     {"role": "user", "content": state_text(short_state)}],
        "temperature": 0, "seed": 42, "max_tokens": MAX_TOKENS,
        "response_format": {"type": "json_schema", "json_schema": {"name": "plan", "schema": SCHEMA}},
    }


def _call(name, arguments, priority):
    return {"name": name, "arguments": arguments, "priority": priority}


def rules(s):
    """The RulePlanner's rules on the short state: the answer key the model is trained on.
    First match wins (from rule_planner.py; see the handoff)."""
    running = s["running"]
    hiding = "reposition_for_concealment" in running
    if s["battery_pct"] < 20:
        return [] if s["concealed"] or hiding else [_call("reposition_for_concealment", {}, 70)]
    if s["seen"] and s["behavior"] == "conceal":
        if not s["concealed"] and not hiding:
            return [_call("reposition_for_concealment", {}, 60)]
        if s["concealed"] and not running:
            return [_call("hold_position", {"seconds": 5}, 30)]
        return []
    if s["seen"]:
        if s["last_goal"] == "approach_target SUCCEEDED":
            return [] if running else [_call("hold_position", {"seconds": 5}, 30)]
        if "approach_target" in running:
            return []
        return [_call("approach_target", {"standoff_meters": 1.5}, 60)]
    if s["last_seen_s"] is not None and s["last_seen_s"] < 20:
        if "scan_with_camera" in running:
            return []
        pan = 0 if s["bearing_deg"] is None else max(-90, min(90, s["bearing_deg"]))
        return [_call("scan_with_camera", {"pan_deg": pan}, 40)]
    if running:
        return []
    if s["zones_left"] > 0:
        return [_call("explore_until_found", {"ttl_seconds": 180}, 20)]
    return [_call("hold_position", {"seconds": 10}, 10)]


def answer_text(calls):
    """The exact answer text the model is trained to write."""
    return json.dumps({"tool_calls": calls}, separators=(",", ":"))
