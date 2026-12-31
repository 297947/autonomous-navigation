"""Offline P7 deterministic replay. All distances are in metres and times in seconds."""

import argparse
import json
from dataclasses import asdict, replace
from math import pi
from pathlib import Path

from scripts import run_p55_closed_loop_benchmark as bench
from shipnav.local_planner.trajectory_planner import RouteReference
from shipnav.simulation.closed_loop_colav import run_recovery
from shipnav.simulation.recovery import Evidence, RecoveryPolicy

ROOT = Path(__file__).resolve().parents[1]
CASES = ("head_on", "renewed_risk", "budget", "missing", "detour", "blocked", "stale")


def frame(a, t):
    # Uniform synthetic depth, external upper power assumption and remaining budget.
    return Evidence(t, (1, 1), a.water, 8, 1, 1000, 6, 4, 500 - 800 * t / 3600, 800, "synthetic P7")


def simulate(name):
    if name not in CASES:
        raise ValueError(name)
    meeting = name in CASES[:4]
    a = bench.setup_for(ROOT, horizon=100 if meeting else 20)
    cfg = (
        bench.config_for(90, 15, recovery_execution_steps=15) if meeting else bench.config_for(5, 4)
    )
    targets = (bench.vessel("head", (720, 0), (-4.5, 0), pi),) if meeting else ()
    if name in ("detour", "blocked"):
        targets = (bench.vessel("distant", (1000, 300), (5, 0), 0),)
    sense = bench.sensor_for(clear_at={"head": 90}, independently_clear=("distant",))
    risk = bench.sensor_for()

    def sensor(t, own, poses):
        if name == "renewed_risk" and t >= 105:
            shot = risk(t, own, poses)
            return replace(
                shot,
                contacts=tuple(
                    replace(c, context=replace(c.context, risk=bench.RiskEvidence.POTENTIAL))
                    for c in shot.contacts
                ),
            )

        return sense(t, own, poses)

    if name in ("detour", "blocked"):
        a = replace(a, route=RouteReference(((0, 0), (800, 240), (1500, 0))))
    revision = (1, 1)

    def observe(t):
        nonlocal revision
        e = frame(a, t)
        if name == "missing" and t >= 90:
            return None
        if name == "budget" and t >= 90:
            return replace(e, remaining_kwh=1)
        if name == "stale" and t >= 5:
            return replace(e, observed_s=t - 1)
        if name in ("detour", "blocked") and t >= 5:
            revision = (1, 2)
            xmax = 1800 if name == "detour" else 1200
            water = replace(a.water, raw_box_m=(-150, -450, xmax, 180))
            return replace(e, revision=revision, water=water)
        return e

    return run_recovery(
        a,
        cfg,
        bench.tracking_for(a),
        bench.ENCOUNTER_CONFIG,
        targets,
        sensor,
        recovery=RecoveryPolicy(observe, lambda: revision, cooldown_s=10),
    )


def record(r):
    return dict(
        status=str(r.status),
        reason=r.reason,
        end_s=r.executed[-1].time_s,
        min_gap_m=r.minimum_truth_hull_gap_bound_m,
        peak_m=r.maximum_cross_track_m,
        events=[asdict(e) for e in r.recovery_events],
        cycles=[
            dict(
                time=c.start_s,
                phase=str(c.phase),
                steps=c.committed_steps,
                xte_m=c.cross_track_m,
                course_rad=c.course_error_rad,
                pending=c.pending_clearance_ids,
                choice=c.selected_candidate_id,
            )
            for c in r.cycles
        ],
    )


def servo(cycles=220, *, backup=True):
    from scripts.run_p68_comparison import ENVELOPE, SAT

    a = bench.setup_for(ROOT)
    return run_recovery(
        a,
        bench.config_for(90, cycles, recovery_execution_steps=1, rejoin_cycles=30),
        bench.tracking_for(a),
        bench.ENCOUNTER_CONFIG,
        (bench.vessel("head", (720, 0), (-4.5, 0), pi),),
        bench.sensor_for(clear_at={"head": 90}),
        recovery=RecoveryPolicy(lambda t: frame(a, t), lambda: (1, 1)),
        envelope=ENVELOPE,
        recovery_response=SAT,
        recovery_backup=backup,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--servo", action="store_true")
    parser.add_argument("--primary-only", action="store_true")
    args = parser.parse_args()
    if args.servo or args.primary_only:
        result = servo(backup=not args.primary_only)
        results = record(result)
        if args.primary_only:
            filename = "p7_servo_primary.json"
        else:
            results["servo_log"] = result.servo_diagnostics
            filename = "p7_servo.json"
        print(result.status, result.reason, result.executed[-1].time_s)
    else:
        results = {}
        for name in CASES:
            result = simulate(name)
            results[name] = record(result)
            print(name, result.status, result.reason, result.executed[-1].time_s, flush=True)
        filename = "p7_recovery.json"
    (ROOT / "results" / filename).write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")
