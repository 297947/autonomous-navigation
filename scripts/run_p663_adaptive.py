"""Compare shifted and fresh initial guesses at identical, newly observed states."""

import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import casadi as ca

from scripts.run_p54_trajectory_benchmark import contact
from scripts.run_p662_blocking import (
    ENCOUNTER_CONFIG,
    ENVELOPE,
    ROLLING,
    SAT,
    Channel,
    EncounterAssessor,
    fixture,
    nt,
    run,
)
from shipnav.local_planner.adaptive_preview import PreviousPreview

PAIRS = [("slow", 200), ("head", 320), ("cross", 340)]
BASE = Path(__file__).resolve().parents[1] / "results/p662_blocking.json"


def prepare(setup, target, width):
    a = SimpleNamespace(**setup)
    plan = nt.tp.plan_local_trajectories(
        **setup, contacts=(target,), assessor=EncounterAssessor(ENCOUNTER_CONFIG)
    )
    plan = nt.select_independent(plan, a, (target,), a.now_s, ENVELOPE)
    if not a.traffic_snapshot_complete or plan.status != nt.tp.PlanStatus.RANKED:
        raise ValueError(plan.reason)
    guide = next(
        c.rollout for c in plan.candidates if c.intent.candidate_id == plan.preferred_candidate_id
    )
    return (
        a,
        guide,
        (target.path, *nt.alternatives(target.path, ENVELOPE)),
        plan.encounters.assessments[0],
        SAT,
        Channel.from_setup(a, width),
    )


def pair(name, width):
    result = dict(case=name, width_m=width)
    setup, target = fixture(name)
    try:
        points, commands, result["initial"] = nt.channel_preview(
            *prepare(setup, target, width),
            tail_block=4 if name == "cross" else 8,
            center_guess=name == "cross",
        )
        previous = PreviousPreview.after(name, points, commands, 10)
        # Synthetic second fix of the same constant-velocity target.
        obs = target.observation
        pos = tuple(
            x + 10 * v for x, v in zip(obs.position_m, obs.ground_velocity_mps, strict=True)
        )
        setup.update(now_s=10.0, initial=points[10].state, current=points[10].actuators)
        fresh = contact(setup, name, pos, obs.ground_velocity_mps, obs.heading_rad)
        path = replace(
            fresh.path,
            observed_at_s=10.0,
            states=tuple(replace(s, time_s=s.time_s + 10) for s in fresh.path.states),
        )
        fresh = replace(
            fresh, observation=replace(fresh.observation, observed_at_s=10.0), path=path
        )
        args = prepare(setup, fresh, width)
        if not previous.matches(args[0], args[3].target_id):
            raise ValueError("shift mismatch")
    except (ValueError, RuntimeError, ArithmeticError) as exc:
        return result | dict(reason=str(exc).splitlines()[-1])
    for key, warm in (("fresh", None), ("shifted", previous.shifted)):
        try:
            _, _, result[key] = nt.channel_preview(*args, tail_block=4, warm_commands=warm)
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            result[key] = dict(reason=str(exc).splitlines()[-1])
    return result


def report(pairs, runs):
    previous = json.loads(BASE.read_text())["rolling"]
    rows = []
    for case, r, old in zip(ROLLING, runs, previous, strict=True):
        d, s, w = case
        if (d, s, w) != (old["distance_m"], old["slow"], old["width_m"]) or (d, s) != (
            r["distance_m"],
            r["slow"],
        ):
            raise ValueError("unmatched scenarios")
        attempts = [a for t in r["trace"] for a in t.get("attempts", [])]
        for t in r["trace"]:
            if t.get("mode") == "long_preview" and not (
                t["min_gap_m"] >= t["reserve_m"] >= t["preferred_m"] and t["bank_m"] >= 0
            ):
                raise ValueError("reserve or bank audit failed")
        rows.append(
            dict(
                width_m=w,
                baseline_end_s=old["end_s"],
                baseline_peak_m=old["peak_m"],
                attempts=len(attempts),
                warm_attempts=sum(a["warm"] for a in attempts),
                verified_long=sum("iterations" in a for a in attempts),
                **r,
            )
        )
    return dict(
        casadi=ca.__version__, servo=vars(SAT), baseline=BASE.name, pairs=pairs, rolling=rows
    )


if __name__ == "__main__":
    runs = [
        run(d, s, hybrid_width_m=w, channel_nmpc=True, long_preview=True, adaptive_preview=True)
        for d, s, w in ROLLING
    ]
    print(json.dumps(report([pair(*c) for c in PAIRS], runs), indent=2, allow_nan=False))
