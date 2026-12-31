"""P5.5 synthetic closed-loop benchmark (research only)."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from math import pi, radians
from pathlib import Path

from scripts.run_p54_trajectory_benchmark import (
    ENCOUNTER_CONFIG,
    NORMAL,
    SCOPE,
    TARGET_HULL,
    VISIBILITY,
    fixture,
)
from shipnav.local_planner.colregs import NavigationContext, RiskEvidence, StandOnStage
from shipnav.local_planner.target_tracking import MotionModel, Observation, TrackingConfig
from shipnav.simulation.closed_loop_colav import (
    ClosedLoopConfig,
    PastClearEvidence,
    ScriptedVessel,
    SensedContact,
    SensorSnapshot,
    SimulationSetup,
    SimulationStatus,
    TruthLeg,
    run_closed_loop,
)


def setup_for(root, *, horizon=100, water_domain="seawater", h_over_t=None):
    args = fixture(root, horizon_s=horizon, water_domain=water_domain, h_over_t=h_over_t)
    del args["traffic_snapshot_complete"]
    return SimulationSetup(**args)


def config_for(prefix, cycles, **overrides):
    return replace(ClosedLoopConfig(
        prefix, cycles, MotionModel.CV, 5, 0.1, 15, radians(8), 2, 1e-8
    ), **overrides)


def tracking_for(setup):
    return TrackingConfig(5, setup.rollout_config.horizon_s+5, 120, 0.1, 0.3, 0)


def vessel(name, position, velocity, heading, *, turns=()):
    return ScriptedVessel(name, position, TARGET_HULL,
                          (TruthLeg(0, velocity, heading), *turns), NORMAL)


def sensor_for(*, clear_at=None, independently_clear=(), missing_at=None, stale_at=None,
               biased_at=None, constant_heading=True):
    """Explicit fixture events, not a risk inference algorithm."""
    clear_at, missing_at = clear_at or {}, missing_at or {}
    stale_at, biased_at = stale_at or {}, biased_at or {}

    def sense(now, own, poses):
        contacts, evidence = [], []
        for pose in poses:
            name = pose.vessel_id
            if name in missing_at.get(now, ()):
                continue
            release = name in clear_at and now >= clear_at[name]
            risk = (RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK
                    if release or name in independently_clear else RiskEvidence.NOMINAL_CLEAR_ONLY)
            timestamp = now-1 if name in stale_at.get(now, ()) else now
            x, y = pose.position_m
            if name in biased_at.get(now, ()):
                x += 20
            observation = Observation(
                name, timestamp, (x, y), pose.ground_velocity_mps, pose.hull
            )
            contacts.append(SensedContact(
                observation, pose.heading_rad, pose.status,
                NavigationContext(SCOPE, VISIBILITY, risk, StandOnStage.INITIAL),
                2, radians(1), constant_heading, "synthetic exact-state sensor fixture",
            ))
            if release:
                evidence.append(PastClearEvidence(
                    name, now, "explicit synthetic scenario clearance event"
                ))
        return SensorSnapshot(tuple(contacts), True, tuple(evidence))
    return sense


def run(setup, config, targets=(), sensor=None):
    return run_closed_loop(setup, config, tracking_for(setup), ENCOUNTER_CONFIG, targets,
                           sensor or sensor_for())


def scenarios(root):
    long = setup_for(root)
    short = setup_for(root, horizon=20)
    fresh = setup_for(root, horizon=20, water_domain="freshwater", h_over_t=1.5)
    head = vessel("head", (720, 0), (-4.5, 0), pi)
    distant = vessel("distant", (1000, 300), (5, 0), 0)
    turn = vessel("turn", (1000, 300), (5, 0), 0,
                  turns=(TruthLeg(2.5, (0, 5), pi/2),))
    overtaking = vessel("slow", (180, 0), (0.8, 0), 0)
    cases = [
        ("route_tracking", short, config_for(5, 4), (), sensor_for(),
         SimulationStatus.BUDGET_COMPLETE),
        ("freshwater_route_tracking", fresh, config_for(5, 4), (), sensor_for(),
         SimulationStatus.BUDGET_COMPLETE),
        ("head_on_short_prefix", long, config_for(30, 5), (head,), sensor_for(),
         SimulationStatus.REVIEW_HALT),
        ("head_on_with_clearance", long, config_for(90, 15, recovery_execution_steps=15), (head,),
         sensor_for(clear_at={"head": 90}), SimulationStatus.ROUTE_REJOINED),
        ("multi_contact_tracking", short, config_for(5, 3),
         (distant, vessel("other", (1100, -300), (5, 0), 0)),
         sensor_for(independently_clear=("distant", "other")), SimulationStatus.BUDGET_COMPLETE),
        ("multi_active_requires_review", long, config_for(30, 3),
         (head, vessel("other_head", (760, 15), (-4.5, 0), pi)),
         sensor_for(), SimulationStatus.REVIEW_HALT),
        ("missing_contact", short, config_for(5, 3), (distant,),
         sensor_for(independently_clear=("distant",), missing_at={5: ("distant",)}),
         SimulationStatus.REVIEW_HALT),
        ("stale_contact", short, config_for(5, 3), (distant,),
         sensor_for(independently_clear=("distant",), stale_at={5: ("distant",)}),
         SimulationStatus.REVIEW_HALT),
        ("target_turn", short, config_for(5, 3), (turn,),
         sensor_for(independently_clear=("turn",)), SimulationStatus.MONITOR_HALT),
        ("prediction_residual", short, config_for(5, 3), (distant,),
         sensor_for(independently_clear=("distant",), biased_at={0: ("distant",)}),
         SimulationStatus.MONITOR_HALT),
        ("initial_overlap", long, config_for(30, 3),
         (vessel("close", (12, 0), (-4.5, 0), pi),),
         sensor_for(), SimulationStatus.NO_ELIGIBLE),
        ("overtaking_premature_clearance", long, config_for(90, 3),
         (vessel("slow", (230, 0), (0.8, 0), 0),),
         sensor_for(clear_at={"slow": 90}), SimulationStatus.REVIEW_HALT),
        ("overtaking_circular_hull_monitor", long, config_for(90, 3),
         (vessel("slow", (150, 0), (0.8, 0), 0),),
         sensor_for(), SimulationStatus.MONITOR_HALT),
        ("overtaking_confirmation", long, config_for(90, 15, recovery_execution_steps=15),
         (overtaking,),
         sensor_for(clear_at={"slow": 90}), SimulationStatus.ROUTE_REJOINED),
    ]
    return cases


def compact(result):
    return {
        "status": result.status, "reason": result.reason, "phase": result.phase,
        "profile_id": result.profile_id, "committed_steps": len(result.executed)-1,
        "end_s": result.executed[-1].time_s,
        "minimum_truth_hull_gap_bound_m": result.minimum_truth_hull_gap_bound_m,
        "maximum_cross_track_m": result.maximum_cross_track_m,
        "final_cross_track_m": result.final_cross_track_m,
        "final_along_route_m": result.final_along_route_m,
        "pending_clearance_ids": result.pending_clearance_ids,
        "active_overtaking_ids": result.active_overtaking_ids,
        "cycles": [asdict(c) for c in result.cycles],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    options = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    output = {}
    for name, setup, config, targets, sensor, expected in scenarios(root):
        result = run(setup, config, targets, sensor)
        output[name] = compact(result) | {
            "expected": expected, "matches": result.status == expected,
        }
        print(name, result.status, len(result.executed)-1,
              round(result.final_cross_track_m, 3), result.pending_clearance_ids, flush=True)
    if options.json_out:
        options.json_out.parent.mkdir(parents=True, exist_ok=True)
        options.json_out.write_text(json.dumps(output, indent=2, allow_nan=False)+"\n")
    return 0 if all(v["matches"] for v in output.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
