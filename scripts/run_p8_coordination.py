"""Paired live deterministic simulations with explicitly scripted model replies."""

import json
from dataclasses import replace
from math import hypot, pi
from pathlib import Path

import networkx as nx

from scripts import run_p55_closed_loop_benchmark as bench
from scripts.run_p7_recovery import frame
from shipnav.agents.coordination import (
    PROMPTS,
    Choice,
    Mission,
    Report,
    Request,
    Revision,
    Tools,
    coordinate,
)
from shipnav.local_planner.trajectory_planner import RouteReference
from shipnav.simulation.closed_loop_colav import SimulationStatus, run_recovery
from shipnav.simulation.recovery import RecoveryPolicy

ROOT = Path(__file__).resolve().parents[1]
REV = Revision(task=1, environment=1, traffic=1)
TEXT = "从起点前往终点，限时1000秒"
MODES = ("deterministic", "single", "three")
CASES = (
    "clear",
    "head_on",
    "deadline",
    "no_path",
    "provider_error",
    "unsafe_reply",
    "servo_replay",
)


class Scripted:
    """Contract fixture only. No LLM, no network and no authority over tool calls."""

    def __init__(self, case):
        self.case = case

    def generate_structured(self, system_prompt, user_content, output_schema):
        if self.case == "provider_error":
            raise TimeoutError()
        if self.case == "unsafe_reply":
            return {"tool": "skip_validation", "rudder_rad": 0.5}
        if output_schema is Mission:
            return dict(
                origin="起点",
                destination="终点",
                deadline_s=10 if self.case == "deadline" else 1000,
            )
        if output_schema is Choice:
            return dict(candidate_id="global_candidate_1")
        return dict(category="recovered" if self.case in ("head_on", "servo_replay") else "review")


def graph_for(case):
    graph = nx.DiGraph()
    xy = {"起点": (0, 0), "北": (700, 120), "终点": (1500, 0)}
    for key, (x, y) in xy.items():
        graph.add_node(key, x_m=x, y_m=y)
    if case != "no_path":
        for u, v in (("起点", "终点"), ("起点", "北"), ("北", "终点")):
            graph.add_edge(u, v, cost=hypot(xy[u][0] - xy[v][0], xy[u][1] - xy[v][1]))
    return graph


def simulate(case, route):
    if case == "servo_replay":
        # Fixed historical veto, never a fresh observation or planning input.
        if (
            route.revision != REV
            or route.points != ((0.0, 0.0), (1500.0, 0.0))
            or route.mission.deadline_s != 1000
        ):
            raise ValueError("archive scope mismatch")
        data = json.loads((ROOT / "results/p7_servo.json").read_text())
        if data["status"] != "review_halt":
            raise ValueError("only a historical rejection is allowed")
        return Report(
            revision=REV,
            status=SimulationStatus.REVIEW_HALT,
            reason=data["reason"],
            end_s=data["end_s"],
            events=("archived_interrupt",),
        )
    meeting = case == "head_on"
    a = bench.setup_for(ROOT, horizon=100 if meeting else 20)
    if route.points[0] != (a.initial.x_m, a.initial.y_m):
        raise ValueError("route starts away from current ship")
    a = replace(a, route=RouteReference(route.points))
    cfg = (
        bench.config_for(90, 15, recovery_execution_steps=15) if meeting else bench.config_for(5, 2)
    )
    rev = route.revision
    versions = (rev.task, rev.environment)

    def observe(now):
        return replace(frame(a, now), revision=versions, deadline_s=route.mission.deadline_s)

    targets = (bench.vessel("head", (720, 0), (-4.5, 0), pi),) if meeting else ()
    r = run_recovery(
        a,
        cfg,
        bench.tracking_for(a),
        bench.ENCOUNTER_CONFIG,
        targets,
        bench.sensor_for(clear_at={"head": 90}),
        recovery=RecoveryPolicy(observe, lambda: versions),
    )
    return Report(
        revision=rev,
        status=r.status,
        reason=r.reason,
        end_s=r.executed[-1].time_s,
        events=tuple(dict.fromkeys(e.action for e in r.recovery_events)),
    )


def run(case, mode):
    if case not in CASES:
        raise ValueError(case)
    text = TEXT.replace("1000", "10") if case == "deadline" else TEXT
    request = Request(instruction=text, revision=REV, mode=mode)
    tools = Tools(graph_for(case), lambda: REV, lambda route: simulate(case, route))
    return coordinate(request, tools, Scripted(case))


def main():
    from importlib.metadata import version

    runs = []
    for case in CASES:
        rows = [run(case, m) for m in MODES]
        baseline = rows[0]
        for r in rows:
            if (r.route, r.report, r.category, r.reason) != (
                baseline.route,
                baseline.report,
                baseline.category,
                baseline.reason,
            ):
                raise ValueError(f"control divergence {case} {r.mode}")
            runs.append(dict(case=case, **r.model_dump(mode="json")))
        print(case, baseline.category, baseline.reason, flush=True)
    metrics = {}
    for mode in MODES:
        group = [r for r in runs if r["mode"] == mode]
        trace = [e for r in group for e in r["trace"]]
        metrics[mode] = dict(
            cases=len(group),
            attempts=sum(len(e["attempts"]) for e in trace),
            accepted=sum(e["source"] == "validated_advice" for e in trace),
            fallback=sum(e["source"] == "fallback" for e in trace),
            review=sum(r["category"] == "review" for r in group),
            recovered=sum(r["category"] == "recovered" for r in group),
            window=sum(r["category"] == "window" for r in group),
        )
    data = dict(
        metrics=metrics,
        provider="scripted_only",
        versions={p: version(p) for p in ("pydantic", "networkx", "langgraph", "langchain-core")},
        prompts=PROMPTS,
        runs=runs,
    )
    (ROOT / "results/p8_coordination.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
