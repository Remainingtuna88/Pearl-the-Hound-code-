"""
RulePlanner — deterministic stand-in for the LLM planner.

Why it exists: on the robot (2026-10-01) LFM2.5-230M failed the basic
"searching, target not seen" decision under every prompt tried (v1, v1b, v2,
v2b). That is the first decision of every mission, so with the LLM in the loop
the demo stalls at the start. This planner encodes the same decision tree the
v2b prompt describes, in plain code, so the rest of the system (action layer,
safety floor, vision, dashboard) can be demonstrated end to end.

It implements the same interface as PlannerClient (`decide(context)` →
PlannerDecision, `healthy()`), so PlannerLoop does not know or care which one
it is talking to. Selected by config.PLANNER_BACKEND ("rules" | "llm").

The LLM planner is untouched. Switching back is one setting; the rule planner
also serves as the reference answer for evaluating LLM prompts.

Decision tree (first match wins):
  1. battery < 20                         → reposition_for_concealment p70
  2. target visible + conceal + not hidden → reposition_for_concealment p60
     target visible + conceal + hidden     → hold_position (watch from cover)
  3. target visible (follow)               → approach_target 1.5 m p60
     (just arrived at standoff             → hold_position, don't churn)
  4. recent sighting, not visible now      → scan_with_camera toward bearing p40
  5. a chassis goal is already running     → no new goal
  6. zones left to search                  → explore_until_found 180 s p20
  7. otherwise                             → hold_position 10 s p10
"""
from __future__ import annotations

import time
from typing import Any

from .planner_client import PlannerDecision, ToolCall

PROMPT_VERSION_LABEL = "rules"


class RulePlanner:
    def decide(self, context: dict[str, Any]) -> PlannerDecision:
        t0 = time.time()
        calls = self._decide(context)
        return PlannerDecision(ok=True, calls=calls, raw="rules",
                               latency_ms=int((time.time() - t0) * 1000),
                               prompt_version=PROMPT_VERSION_LABEL)

    @staticmethod
    def _decide(ctx: dict[str, Any]) -> list[ToolCall]:
        goals = ctx.get("goals", {}) or {}
        active = goals.get("active", []) or []
        active_names = {a.get("action") for a in active}
        recent = goals.get("recent", []) or []
        vision = ctx.get("vision", {}) or {}
        seen = bool(vision.get("match"))
        bat = ctx.get("battery_pct")
        behavior = ctx.get("behavior", "follow")
        concealed = bool(ctx.get("concealed"))
        age = ctx.get("last_sighting_age_s")

        # 1. low battery: get to cover
        if bat is not None and bat < 20:
            if "reposition_for_concealment" in active_names or concealed:
                return []
            return [ToolCall("reposition_for_concealment", {}, 70)]

        # 2–3. target visible
        if seen:
            if behavior == "conceal":
                if not concealed and "reposition_for_concealment" not in active_names:
                    return [ToolCall("reposition_for_concealment", {}, 60)]
                if concealed and not active:
                    return [ToolCall("hold_position", {"seconds": 5}, 30)]
                return []
            just_arrived = bool(recent) and recent[0].get("action") == "approach_target" \
                and recent[0].get("state") == "SUCCEEDED"
            if just_arrived:
                return [] if active else [ToolCall("hold_position", {"seconds": 5}, 30)]
            if "approach_target" in active_names:
                return []
            return [ToolCall("approach_target", {"standoff_meters": 1.5}, 60)]

        # 4. lost it recently: look where it was
        if age is not None and age < 20:
            if "scan_with_camera" in active_names:
                return []
            bearing = vision.get("bearing_deg") or 0.0
            return [ToolCall("scan_with_camera", {"pan_deg": max(-90.0, min(90.0, float(bearing)))}, 40)]

        # 5. something is already running: let it work
        if active:
            return []

        # 6. search
        if ctx.get("zones_unsearched"):
            return [ToolCall("explore_until_found", {"ttl_seconds": 180}, 20)]

        # 7. nothing left to do
        return [ToolCall("hold_position", {"seconds": 10}, 10)]

    def healthy(self) -> bool:
        return True
