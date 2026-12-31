"""P6.7 closed-loop fault injection on matched synthetic P5 fixtures."""

import json
from contextlib import ExitStack
from dataclasses import replace
from unittest.mock import patch

import casadi as ca

from scripts import run_p653_following as fixture
from shipnav.simulation import fallback
from shipnav.simulation.fallback import Protection
from shipnav.simulation.rolling_traffic import RollingTraffic

POLICY = Protection(10.0, 0.4)


def run(fault="normal", distance=400, width=200, cycles=2):
    policy = Protection(1e-6, 0.4) if fault == "deadline" else POLICY
    original = fixture.run_closed_loop
    propose = RollingTraffic.propose

    def inject(ctrl, a, guide):
        if a.now_s == 0:
            if fault == "infeasible":
                raise RuntimeError("Infeasible_Problem_Detected")
            if fault == "numerical":
                raise FloatingPointError("nonfinite optimizer output")
            if fault in ("timeout", "p5_only"):
                raise TimeoutError("synthetic timeout")
        points, commands = propose(ctrl, a, guide)
        if fault == "physical" and a.now_s == 0:
            bad = replace(commands[0], shaft_rps=a.limits.shaft_max_rps + 1.0)
            commands = (bad, *commands[1:])
        return points, commands

    def protected(setup, config, tracking, encounter, targets, sensor, **kw):
        def observe(now, own, poses):
            snapshot = sensor(now, own, poses)
            if fault == "missing" and now == 1:
                return replace(snapshot, contacts=(), complete=False)
            return snapshot

        if fault == "jump":
            targets = (
                replace(targets[0], legs=(targets[0].legs[0], fixture.TruthLeg(1, (2.0, 0), 0))),
            )
        return original(
            setup, config, tracking, encounter, targets, observe, protection=policy, **kw
        )

    with ExitStack() as stack:
        stack.enter_context(patch.object(fixture, "run_closed_loop", protected))
        stack.enter_context(patch.object(RollingTraffic, "propose", inject))
        if fault == "p5_only":
            stack.enter_context(
                patch.object(
                    fallback, "follow", side_effect=ValueError("injected follow rejection")
                )
            )
        result = fixture.run(distance, cycles=cycles, hybrid_width_m=width, channel_nmpc=True)
    return dict(fault=fault, width_m=width, cycles=cycles, policy=vars(policy), **result)


CASES = [
    ("normal", 400, 2),
    ("timeout", 400, 2),
    ("infeasible", 400, 1),
    ("numerical", 400, 1),
    ("physical", 400, 1),
    ("p5_only", 400, 1),
    ("deadline", 400, 1),
    ("normal", 300, 1),
    ("normal", 140, 1),
    ("missing", 400, 2),
    ("jump", 400, 2),
]


def report(rows):
    for (fault, distance, cycles), r in zip(CASES, rows, strict=True):
        if (fault, distance, cycles) != (r["fault"], r["distance_m"], r["cycles"]):
            raise ValueError("unmatched cases")
        steps = 0
        for row in r["trace"]:
            if row["committed_steps"] not in (0, 1) or row["time_s"] != steps:
                raise ValueError("invalid protected execution")
            if row["committed_steps"] and not (
                row["bank_m"] >= 0
                and row["min_gap_m"] >= row["reserve_m"] >= row["preferred_m"] >= 0
            ):
                raise ValueError("unverified control")
            steps += row["committed_steps"]
        if r["end_s"] != steps:
            raise ValueError("missing step record")
    return dict(casadi=ca.__version__, servo=vars(fixture.SAT), runs=rows)


if __name__ == "__main__":
    print(json.dumps(report([run(f, d, cycles=n) for f, d, n in CASES]), indent=2, allow_nan=False))
