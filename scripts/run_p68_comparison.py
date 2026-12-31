"""Paired, serial, noncooperative one-step simulation on the P6.7 safety gates."""

import json
from dataclasses import asdict, dataclass, replace
from math import cos, radians, sin
from time import perf_counter
from unittest.mock import patch

import casadi as ca

from scripts.run_p67_protection import POLICY
from scripts.run_p653_following import (
    ENVELOPE,
    SAT,
    RiskEvidence,
    ScriptedVessel,
    TruthLeg,
    enable,
    fleet,
    observer,
)
from shipnav.simulation import closed_loop_colav as loop
from shipnav.simulation import fallback as fb

METHODS = ("route", "p5_cv", "p5_multi", "nmpc", "protected")


@dataclass(frozen=True)
class Case:
    name: str
    distance_m: int
    cycles: int
    event: str = "steady"
    width_m: int = 200


CASES = (
    Case("tight", 140, 3),
    Case("reserve", 300, 5),
    Case("missing", 400, 3, "missing"),
    Case("slowdown", 400, 3, "slowdown"),
    Case("turn", 400, 3, "turn"),
    Case("approach", 400, 10),
)


def setup_pair():
    a, b = fleet.pair(*fleet.cases()["overtaking"])
    a = enable(a)
    cfg = replace(
        a.setup.rollout_config,
        max_candidates=20,
        heading_offsets_rad=tuple(map(radians, (0, -10, -20, -35, 35, -55, 55, -65, 65))),
    )
    return replace(a, setup=replace(a.setup, rollout_config=cfg)), b


def world(case, a, b):
    legs = [TruthLeg(0, (2.5, 0), 0)]
    if case.event == "slowdown":
        legs.append(TruthLeg(1, (2, 0), 0))
    elif case.event == "turn":
        angle = radians(20)
        legs.append(TruthLeg(1, (2.5 * cos(angle), 2.5 * sin(angle)), angle))
    elif case.event not in ("missing", "steady"):
        raise ValueError("unknown event")
    target = ScriptedVessel(
        "B", (case.distance_m, 0), b.setup.domain.hull, tuple(legs), b.setup.own_status
    )
    sample = observer(a)

    def sense(now, own, poses):
        shot = sample(now, own, poses)
        if case.event == "missing" and now == 1:
            return replace(shot, contacts=(), complete=False, clearance=())
        return replace(
            shot,
            clearance=(),
            contacts=tuple(
                replace(c, context=replace(c.context, risk=RiskEvidence.POTENTIAL))
                for c in shot.contacts
            ),
        )

    return target, sense


def run(pair, case, method):
    if method not in METHODS:
        raise ValueError("unknown method")
    a, b = pair
    target, sensor = world(case, a, b)
    selector, gate, solve = fb.select, loop.select_independent, ca.Opti.solve
    cv_key = None
    solves = []
    decisions = []

    def screen(plan, *args):
        nonlocal cv_key
        cv_key = plan.preferred_candidate_id
        return gate(plan, *args)

    def timed_solve(opti, *args, **kw):
        start = perf_counter()
        passed = False
        try:
            solution = solve(opti, *args, **kw)
            passed = bool(solution.stats()["success"])
            return solution
        finally:
            solves.append(dict(ms=1000 * (perf_counter() - start), converged=passed))

    def choose(ctrl, current, plan, paths, row):
        row.update(cv=cv_key, robust=plan.preferred_candidate_id)
        start = perf_counter()
        try:
            return selector(ctrl, current, plan, paths, row, method=method, cv_key=cv_key)
        finally:
            decisions.append(1000 * (perf_counter() - start))

    start = perf_counter()
    with (
        patch.object(loop, "select_independent", screen),
        patch.object(fb, "select", choose),
        patch.object(ca.Opti, "solve", timed_solve),
    ):
        result = loop.run_closed_loop(
            a.setup,
            replace(a.config, max_cycles=case.cycles, execution_steps=1),
            a.tracking,
            a.encounter,
            (target,),
            sensor,
            envelope=ENVELOPE,
            rolling_response=SAT,
            hybrid_width_m=case.width_m,
            channel_nmpc=True,
            protection=POLICY,
        )
    elapsed = perf_counter() - start
    return metrics(case, method, result, elapsed, solves, decisions)


def metrics(case, method, r, elapsed, solves, decisions):
    pts = r.executed

    def variation(field):
        values = [getattr(p.actuators, field) for p in pts]
        return sum(abs(b - a) for a, b in zip(values, values[1:]))

    records = []
    for cycle, row in zip(r.cycles, r.servo_diagnostics, strict=True):
        records.append(
            dict(
                **row,
                xte_m=cycle.cross_track_m,
                hull_gap_m=cycle.minimum_truth_hull_gap_bound_m,
                active=cycle.pending_clearance_ids,
                progress_m=cycle.along_route_m,
            )
        )
    return dict(
        case=case.name,
        method=method,
        status=str(r.status),
        reason=r.reason,
        duration_s=pts[-1].time_s - pts[0].time_s,
        peak_m=r.maximum_cross_track_m,
        minimum_gap_m=r.minimum_truth_hull_gap_bound_m,
        progress_m=r.final_along_route_m,
        rudder_tv_rad=variation("rudder_rad"),
        shaft_tv_rps=variation("shaft_rps"),
        solves=solves,
        decision_ms=decisions,
        wall_s=elapsed,
        trace=records,
    )


def validate(case, method, row):
    if (row["case"], row["method"]) != (case.name, method):
        raise ValueError("missing or reordered pair")
    trace = row["trace"]
    if not 1 <= len(trace) <= case.cycles or trace[-1]["outcome"] != row["status"]:
        raise ValueError("invalid terminal record")
    if row["status"] not in {str(s) for s in loop.SimulationStatus}:
        raise ValueError("unknown result")
    if not all(
        0 <= ms < float("inf")
        for ms in [1000 * row["wall_s"], *row["decision_ms"], *(s["ms"] for s in row["solves"])]
    ):
        raise ValueError("invalid timing")
    count = 0
    for index, t in enumerate(trace):
        step = t["committed_steps"]
        if t["time_s"] != index or step not in (0, 1) or (not step and index != len(trace) - 1):
            raise ValueError("invalid observation or commit grid")
        if step:
            if t["mode"] not in (("nmpc", "p5", "follow") if method == "protected" else (method,)):
                raise ValueError("unexpected control mode")
            if not (
                t["min_gap_m"] >= t["reserve_m"] >= t["preferred_m"] >= 0
                and t["bank_m"] >= 0
                and t["hull_gap_m"] > 0
            ):
                raise ValueError("unverified execution")
            count += 1
    if row["duration_s"] != count or (
        row["status"] == "cycle_budget_completed" and count != case.cycles
    ):
        raise ValueError("inconsistent duration")
    gaps = [t["hull_gap_m"] for t in trace if t["committed_steps"]]
    if min(gaps, default=None) != row["minimum_gap_m"]:
        raise ValueError("incorrect executed clearance")
    if method not in ("nmpc", "protected") and row["solves"]:
        raise ValueError("unexpected optimizer call")


def aggregate(runs):
    import statistics
    from collections import Counter

    pairs = []
    expected = [(case, method) for case in CASES for method in METHODS]
    for (case, method), row in zip(expected, runs, strict=True):
        validate(case, method, row)
    for case in CASES:
        group = [r for r in runs if r["case"] == case.name]
        if (
            len(
                {
                    (
                        r["trace"][0].get("cv"),
                        r["trace"][0].get("robust"),
                        r["trace"][0].get("preferred_m"),
                    )
                    for r in group
                }
            )
            != 1
        ):
            raise ValueError("unmatched initial planning evidence")
        common = int(min(r["duration_s"] for r in group))
        pairs.append(
            dict(
                case=case.name,
                common_s=common,
                arms=[
                    dict(
                        method=r["method"],
                        duration_s=r["duration_s"],
                        status=r["status"],
                        common_min_gap_m=min(
                            (t["hull_gap_m"] for t in r["trace"][:common]), default=None
                        ),
                        common_peak_m=max(
                            (abs(t["xte_m"]) for t in r["trace"][:common]), default=None
                        ),
                    )
                    for r in group
                ],
            )
        )
    totals = {}
    for method in METHODS:
        group = [r for r in runs if r["method"] == method]
        solves = [s for r in group for s in r["solves"]]
        committed = [t for r in group for t in r["trace"] if t["committed_steps"]]
        times = [d for r in group for d in r["decision_ms"]]
        totals[method] = dict(
            statuses=dict(Counter(r["status"] for r in group)),
            steps=len(committed),
            end_to_end_ms_per_attempt=1000
            * sum(r["wall_s"] for r in group)
            / sum(len(r["trace"]) for r in group),
            committed_modes=dict(Counter(t["mode"] for t in committed)),
            fallback_steps=sum(t["mode"] in ("follow", "p5") for t in committed),
            solve_calls=len(solves),
            solve_failures=sum(not s["converged"] for s in solves),
            solve_median_ms=statistics.median(s["ms"] for s in solves) if solves else None,
            decision_median_ms=statistics.median(times) if times else None,
            primary_vetoes=sum(
                any(x["source"] == "nmpc" for x in t["rejected"]) for r in group for t in r["trace"]
            ),
        )
    return dict(totals=totals, pairs=pairs)


def report(pair, runs):
    import platform

    a, b = pair
    return dict(
        version="P6.8",
        base_commit="0025e9875fcb23a76534b15d10a846039f1c25bf",
        casadi=ca.__version__,
        python=platform.python_version(),
        cases=[asdict(c) for c in CASES],
        policy=asdict(POLICY),
        envelope=asdict(ENVELOPE),
        servo=asdict(SAT),
        profile=a.setup.profile.profile_id,
        loading=a.setup.profile.navigation_geometry.loading_id,
        peer_profile=b.setup.profile.profile_id,
        own_hull=a.setup.domain.hull.model_dump(),
        peer_hull=b.setup.domain.hull.model_dump(),
        peer_initial_velocity_mps=[2.5, 0],
        peer_event_time_s=1,
        slow_velocity_mps=[2, 0],
        turn_degrees=20,
        limits=asdict(a.setup.limits),
        screen=asdict(a.setup.screen_config),
        domain_policy=asdict(a.setup.domain.policy),
        manoeuvre=asdict(a.setup.domain.manoeuvre),
        initial_actuators=asdict(a.setup.current),
        initial=a.setup.initial.model_dump(),
        rollout=asdict(a.setup.rollout_config),
        route=a.setup.route.points_m,
        task_completion_assessed=False,
        **aggregate(runs),
    )


if __name__ == "__main__":
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=Path("results"))
    out = parser.parse_args().out
    out.mkdir(parents=True, exist_ok=True)
    pair = setup_pair()
    runs = [run(pair, c, m) for c in CASES for m in METHODS]
    summary = report(pair, runs)
    (out / "p68_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    (out / "p68_runs.json").write_text(
        "[\n" + ",\n".join(json.dumps(r, allow_nan=False) for r in runs) + "\n]\n"
    )
