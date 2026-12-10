"""
FtPlannerClient — the FINE-TUNED planner model (plannerft-230m-short-Q8_0.gguf).

Added 2026-12-03. Selected with MENTORPI_PLANNER=ft (config.PLANNER_BACKEND), so
config.py is not touched. Same interface as PlannerClient and RulePlanner:
`decide(context) -> PlannerDecision`, `healthy()`; PlannerLoop doesn't know which
one it is talking to.

How it differs from PlannerClient: the fine-tuned model was trained on a SHORT
state and a SHORT prompt, built by planner_ft.py (the file shared with the
training notebook). This client only:
  1. fills in a battery number when the robot has none (see UNKNOWN_BATTERY_PCT),
  2. builds the exact request with planner_ft.make_request(planner_ft.to_short_state(...)),
  3. POSTs it to the planner llama-server (config.PLANNER_URL, port 8081),
  4. checks the answer with the SAME validator as PlannerClient (parse_planner_output).
Never raises: on timeout / dead server / bad output it returns ok=False and the
loop applies the usual safe fallback (hold_position 3 s, only if nothing is running).
"""
from __future__ import annotations

import time
from typing import Any

import requests

from .. import config
from ..logging_setup import get_logger, log_event
from . import planner_ft
from .planner_client import PlannerDecision, parse_planner_output

log = get_logger(__name__)

PROMPT_VERSION_LABEL = "ft-short"

#: This robot has no battery topic, so context["battery_pct"] is None. The model
#: was trained on numbers. 100 means "not low", which is exactly how the
#: RulePlanner treats an unknown battery (its low-battery rule needs a number < 20).
UNKNOWN_BATTERY_PCT = 100


def short_state_for(context: dict[str, Any]) -> dict[str, Any]:
    """The robot's planner context -> the short state the fine-tuned model reads."""
    ctx = dict(context)
    if ctx.get("battery_pct") is None:
        ctx["battery_pct"] = UNKNOWN_BATTERY_PCT
    return planner_ft.to_short_state(ctx)


class FtPlannerClient:
    def __init__(self, url: str = config.PLANNER_URL, timeout: float = config.PLANNER_TIMEOUT_S) -> None:
        self.url = url
        self.timeout = timeout
        self._session = requests.Session()

    def decide(self, context: dict[str, Any]) -> PlannerDecision:
        t0 = time.time()
        try:
            short = short_state_for(context)
            body = planner_ft.make_request(short)
        except Exception as e:                      # a context field we didn't expect
            return self._fail(f"could not build short state: {e!r}", t0)
        try:
            r = self._session.post(self.url, json=body, timeout=self.timeout)
            if r.status_code != 200:
                return self._fail(f"http {r.status_code}: {r.text[:120]}", t0)
            msg = r.json()["choices"][0]["message"]
        except requests.Timeout:
            return self._fail("timeout", t0)
        except requests.ConnectionError:
            return self._fail("connection_error (planner server down?)", t0)
        except (KeyError, IndexError, TypeError, ValueError) as e:
            return self._fail(f"unexpected response shape: {e}", t0)
        except Exception as e:
            return self._fail(f"unexpected: {e!r}", t0)

        text = msg.get("content")
        calls, dropped, fatal = parse_planner_output(text, None)
        dec = PlannerDecision(ok=fatal is None, calls=calls, error=fatal, raw=text,
                              latency_ms=int((time.time() - t0) * 1000),
                              prompt_version=PROMPT_VERSION_LABEL, dropped=dropped)
        log_event(log, "planner.decision", ok=dec.ok, prompt_version=PROMPT_VERSION_LABEL,
                  latency_ms=dec.latency_ms,
                  calls=[{"name": c.name, "args": c.arguments, "priority": c.priority} for c in calls],
                  dropped=dropped, error=fatal, short_state=short, raw=(text or "")[:300])
        return dec

    def _fail(self, error: str, t0: float) -> PlannerDecision:
        log_event(log, "planner.error", error=error, prompt_version=PROMPT_VERSION_LABEL)
        return PlannerDecision(ok=False, error=error, latency_ms=int((time.time() - t0) * 1000),
                               prompt_version=PROMPT_VERSION_LABEL)

    def healthy(self) -> bool:
        base = self.url.split("/v1/")[0]
        try:
            return self._session.get(base + config.MODEL_HEALTH_PATH, timeout=1.5).status_code == 200
        except requests.RequestException:
            return False
