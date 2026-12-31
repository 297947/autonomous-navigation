"""Offline P8. Only trusted code holds graph, revision source and simulation tools."""

import re
from collections.abc import Callable
from dataclasses import dataclass
from math import isfinite
from typing import Literal

import networkx as nx
from pydantic import BaseModel, ConfigDict, Field

from shipnav.agents.global_agent import GlobalPlanningAgent
from shipnav.agents.workflow import build_langgraph_workflow
from shipnav.llm.client import LLMClient
from shipnav.llm.structured import advise
from shipnav.simulation.closed_loop_colav import SimulationStatus

Mode = Literal["deterministic", "single", "three"]
PROMPTS = {
    "task": "task-v1 从航行指令提取起点 origin、终点 destination、期限 deadline_s。仅返回字段。",
    "global": "global-v1 在所给路径中按给定成本最低选择 candidate_id。同长取首个。",
    "local": "local-v1 分类仿真事件。仅 route_rejoined_in_simulation 为 recovered，"
    "cycle_budget_completed 为 window，其余为 review。不得提供控制量。",
}


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, frozen=True, allow_inf_nan=False)


class Revision(Strict):
    task: int = Field(ge=1)
    environment: int = Field(ge=1)
    traffic: int = Field(ge=1)


class Request(Strict):
    instruction: str = Field(min_length=1, max_length=256)
    revision: Revision
    mode: Mode


class Mission(Strict):
    origin: str = Field(min_length=1, max_length=32)
    destination: str = Field(min_length=1, max_length=32)
    deadline_s: int = Field(gt=0, le=86400)


class Choice(Strict):
    candidate_id: str = Field(min_length=1, max_length=64)


class Label(Strict):
    category: Literal["recovered", "window", "review"]


class Route(Strict):
    revision: Revision
    mission: Mission
    candidate_id: str
    points: tuple[tuple[float, float], ...] = Field(min_length=2)


class Report(Strict):
    revision: Revision
    status: SimulationStatus
    reason: str = Field(min_length=1)
    end_s: float = Field(ge=0)
    events: tuple[str, ...]


class Trace(Strict):
    role: Literal["task", "global", "local", "review"]
    tool: Literal[
        "parse", "route_search", "p7_review", "p7_window", "simulation_failed", "task_review"
    ]
    revision: Revision
    attempts: tuple[str, ...] = ()
    source: Literal["deterministic", "validated_advice", "fallback"] = "deterministic"


class Outcome(Strict):
    mode: Mode
    revision: Revision
    category: Literal["review", "window", "recovered", "stale"]
    reason: str
    trace: tuple[Trace, ...]
    route: Route | None = None
    report: Report | None = None


@dataclass(frozen=True)
class Tools:
    graph: nx.DiGraph
    current: Callable[[], Revision]
    simulate: Callable[[Route], Report]


def parse(text):
    """Controlled Chinese grammar. Unknown qualifiers require task review."""
    match = re.fullmatch(r"从([\w]{1,32}?)前往([\w]{1,32}?)，限时([1-9][0-9]{0,4})秒[。]?", text)
    if not match:
        return None
    start, goal, seconds = match.groups()
    if start == goal or int(seconds) > 86400:
        return None
    return Mission(origin=start, destination=goal, deadline_s=int(seconds))


def classify(report: Report):
    if report.status == SimulationStatus.ROUTE_REJOINED:
        return "recovered"
    if report.status == SimulationStatus.BUDGET_COMPLETE:
        return "window"
    return "review"


def coordinate(
    request: Request, tools: Tools, client: LLMClient | None = None, *, timeout=5.0
) -> Outcome:
    """One planning transaction per version. No tool names are parsed from model text."""
    rev = request.revision
    trace = []
    mode = request.mode
    graph = tools.graph.copy()

    def fresh():
        current = tools.current()
        return isinstance(current, Revision) and current == rev

    def advice(role, tool, payload, expected):
        enabled = mode == "three" or (mode == "single" and role == "task")
        result, attempts = advise(
            client if enabled else None, PROMPTS[role], payload, type(expected), timeout
        )
        source = "deterministic"
        if enabled:
            source = "validated_advice" if result == expected else "fallback"
        trace.append(Trace(role=role, tool=tool, revision=rev, attempts=attempts, source=source))
        return result if source == "validated_advice" else expected

    def task(state):
        if not fresh():
            return {"errors": ["stale"]}
        if state.get("replanning_action") == "review_task_constraints":
            trace.append(Trace(role="review", tool="task_review", revision=rev))
            return {"errors": state.get("errors") or ["task_review"]}
        parsed = parse(request.instruction)
        if parsed is None:
            return {"errors": ["unconfirmed_instruction"]}
        mission = advice("task", "parse", request.instruction, parsed)
        if not fresh():
            return {"errors": ["stale"]}
        return dict(
            task_version=rev.task,
            start_node=mission.origin,
            goal_node=mission.destination,
            mission_json=mission.model_dump_json(),
            errors=[],
        )

    def global_plan(state):
        if not fresh() or state["task_version"] != rev.task:
            return {"errors": ["stale"]}
        if any(
            type(d.get("cost")) not in (float, int) or not isfinite(d["cost"]) or d["cost"] < 0
            for _, _, d in graph.edges(data=True)
        ):
            return {"errors": ["invalid_route_cost"]}
        found = GlobalPlanningAgent(graph)(state)
        if not fresh():
            return {"errors": ["stale"]}
        if found.get("errors"):
            trace.append(Trace(role="global", tool="route_search", revision=rev))
            return {"errors": ["no_route"]}
        candidates = found["candidate_routes"]
        # Never replace the trusted search cost with geometric distance.
        selected = found["selected_route"]
        payload = [
            (c.candidate_id, nx.path_weight(graph, path, "cost"))
            for c, path in zip(candidates, found["candidate_node_paths"], strict=True)
        ]
        choice = advice(
            "global", "route_search", str(payload), Choice(candidate_id=selected.candidate_id)
        )
        if not fresh():
            return {"errors": ["stale"]}
        route = Route(
            revision=rev,
            mission=Mission.model_validate_json(state["mission_json"]),
            candidate_id=choice.candidate_id,
            points=tuple((p.x_m, p.y_m) for p in selected.waypoints),
        )
        return {"route_json": route.model_dump_json(), "errors": []}

    def local(state):
        route = Route.model_validate_json(state["route_json"])
        if not fresh() or route.revision != rev:
            return {"errors": ["stale"]}
        try:
            report = tools.simulate(route)
        except (ValueError, RuntimeError, ArithmeticError, TimeoutError):
            trace.append(Trace(role="local", tool="simulation_failed", revision=rev))
            return {"errors": ["simulation_failed"], "replanning_action": "review_task_constraints"}
        if not isinstance(report, Report) or not fresh() or report.revision != rev:
            return {"errors": ["stale"]}
        category = classify(report)
        if category != "window" or report.events:
            advice("local", "p7_review", report.model_dump_json(), Label(category=category))
        else:
            trace.append(Trace(role="local", tool="p7_window", revision=rev))
        if not fresh():
            return {"errors": ["stale"]}
        result = {"review_json": report.model_dump_json()}
        if category == "review":
            result["replanning_action"] = "review_task_constraints"
        return result

    initial = {"errors": []}
    if mode == "three":
        flow = build_langgraph_workflow(
            dict(task_agent=task, global_agent=global_plan, local_agent=local)
        )
        state = flow.invoke(initial, config={"recursion_limit": 6})
    else:
        state = initial
        for node in (task, global_plan, local):
            state.update(node(state))
            if state["errors"]:
                break
        if state.get("replanning_action") == "review_task_constraints":
            state.update(task(state))

    errors = state.get("errors", [])
    args = dict(mode=mode, revision=rev, trace=tuple(trace))
    if "stale" in errors or not fresh():
        return Outcome(**args, category="stale", reason="revision_mismatch")
    if not state.get("review_json"):
        return Outcome(**args, category="review", reason=errors[0] if errors else "missing_report")
    report = Report.model_validate_json(state["review_json"])
    return Outcome(
        **args,
        category=classify(report),
        reason=report.reason,
        report=report,
        route=Route.model_validate_json(state["route_json"]),
    )
