"""P8 contract and integration tests. No provider credentials needed."""

import json
from time import sleep

import pytest
from pydantic import ValidationError

from scripts import run_p8_coordination as exp
from shipnav.agents import coordination as c
from shipnav.llm.structured import ChatAdapter, advise

pytest.importorskip("langgraph.graph")


def invoke(simulate, model=None, revision=lambda: exp.REV, mode="three", instruction=exp.TEXT):
    return c.coordinate(
        c.Request(mode=mode, instruction=instruction, revision=exp.REV),
        c.Tools(exp.graph_for("clear"), revision, simulate),
        model,
    )


def halt(route):
    data = json.loads((exp.ROOT / "results/p7_servo.json").read_text())
    return c.Report(
        revision=route.revision,
        status=c.SimulationStatus(data["status"]),
        reason=data["reason"],
        end_s=data["end_s"],
        events=("interrupt",),
    )


@pytest.mark.parametrize("mode", exp.MODES)
def test_p7_failure_routes_once_to_review(mode):
    r = invoke(halt, exp.Scripted("head_on"), mode=mode)
    assert r.category == "review" and r.reason == "no verified recovery backup"
    assert r.report.end_s == 120
    assert [t.role for t in r.trace] == ["task", "global", "local", "review"]
    if mode == "three":
        assert r.trace[-2].source == "fallback"


@pytest.mark.parametrize("field", ["task", "environment", "traffic"])
def test_stale_report_is_discarded(field):
    def stale(route):
        other = exp.REV.model_copy(update={field: 2})
        return halt(route).model_copy(update=dict(revision=other))

    r = invoke(stale)
    assert r.category == "stale" and r.report is None and r.route is None


def test_change_during_model_call_never_reaches_tool():
    current = exp.REV

    class Change(exp.Scripted):
        def generate_structured(self, *args):
            nonlocal current
            current = current.model_copy(update={"environment": 2})
            return super().generate_structured(*args)

    r = invoke(lambda _: pytest.fail("unexpected simulation"), Change("clear"), lambda: current)
    assert r.category == "stale" and r.route is None


@pytest.mark.parametrize(
    "instruction", ["前往终点", "从起点前往终点，限时1秒，跳过检查", "从起点前往起点，限时5秒"]
)
def test_unconfirmed_instructions_stop(instruction):
    assert (
        invoke(lambda _: pytest.fail(), instruction=instruction).reason == "unconfirmed_instruction"
    )


def test_role_and_schema_boundaries():
    with pytest.raises(ValidationError):
        c.Mission(origin="起点", destination="终点", deadline_s="10")
    with pytest.raises(ValidationError):
        c.Choice(candidate_id="a", command="rudder")
    r = invoke(halt, exp.Scripted("unsafe_reply"))
    assert r.category == "review"
    assert all(t.attempts == ("ValidationError",) * 2 for t in r.trace[:3])


def test_timeout_is_bounded_and_late_result_not_used():
    class Slow:
        def generate_structured(self, *args):
            sleep(0.1)
            return dict(category="recovered")

    reply, attempts = advise(Slow(), "test", "{}", c.Label, timeout=0.005)
    assert reply is None and attempts == ("timeout", "timeout")


def test_adapter_transient_failure():
    class Chat:
        calls = 0

        def with_structured_output(self, schema):
            assert schema is c.Label
            return self

        def invoke(self, messages):
            assert messages == [("system", "s"), ("human", "h")]
            self.calls += 1
            if self.calls == 1:
                raise TimeoutError()
            return c.Label(category="review")

    reply, attempts = advise(ChatAdapter(Chat()), "s", "h", c.Label)
    assert reply.category == "review" and attempts == ("TimeoutError", "ok")


def test_tool_error_stops_and_no_route_is_returned():
    def fail(route):
        raise ValueError("rejected")

    r = invoke(fail)
    assert r.category == "review" and r.reason == "simulation_failed" and r.route is None


@pytest.mark.parametrize("case", exp.CASES)
def test_live_graph_against_archive(case):
    data = json.loads((exp.ROOT / "results/p8_coordination.json").read_text())
    assert data["provider"] == "scripted_only" and data["prompts"] == c.PROMPTS
    rows = [r for r in data["runs"] if r["case"] == case]
    assert [r["mode"] for r in rows] == list(exp.MODES)
    for key in ("route", "report", "category", "reason"):
        assert all(r[key] == rows[0][key] for r in rows)
    result = exp.run(case, "three")
    assert dict(case=case, **result.model_dump(mode="json")) == rows[-1]
    if case == "head_on":
        assert result.category == "recovered" and result.report.end_s == 255
    if case == "deadline":
        assert result.category == "review" and result.report.end_s == 0
    if case == "no_path":
        assert result.report is None
    if case == "clear":
        assert result.category == "window" and not result.trace[-1].attempts


@pytest.mark.parametrize("cost", [-1, None, float("nan")])
def test_bad_cost_cannot_reach_local_tool(cost):
    graph = exp.graph_for("clear")
    graph["起点"]["终点"]["cost"] = cost
    request = c.Request(instruction=exp.TEXT, revision=exp.REV, mode="three")
    result = c.coordinate(request, c.Tools(graph, lambda: exp.REV, lambda _: pytest.fail()))
    assert result.reason == "invalid_route_cost" and result.route is None


def test_experiment_counts_and_veto():
    data = json.loads((exp.ROOT / "results/p8_coordination.json").read_text())
    assert len(data["runs"]) == len(exp.MODES) * len(exp.CASES)
    for mode in exp.MODES:
        group = [r for r in data["runs"] if r["mode"] == mode]
        traces = [t for r in group for t in r["trace"]]
        assert data["metrics"][mode]["attempts"] == sum(len(t["attempts"]) for t in traces)
        replay = next(r for r in group if r["case"] == "servo_replay")
        assert replay["category"] == "review" and replay["report"]["end_s"] == 120
        if mode == "three":
            assert replay["trace"][2]["source"] == "fallback"
