"""P5.6 bounded encounter-continuity and compatible-duty simulation fixtures."""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from math import cos, pi, radians, sin
from pathlib import Path

from scripts.run_p55_closed_loop_benchmark import (
    compact,
    config_for,
    run,
    sensor_for,
    setup_for,
    vessel,
)
from shipnav.local_planner.encounter_continuity import ContinuationPolicy
from shipnav.local_planner.trajectory_planner import JointPlanningMode
from shipnav.simulation.closed_loop_colav import SimulationStatus


def policy_for(**overrides):
    return replace(ContinuationPolicy(
        250, 40, radians(5), radians(5), 0.5, 5, radians(85), 512
    ), **overrides)


def config_p56(prefix, cycles, **overrides):
    return replace(config_for(
        prefix, cycles, recovery_execution_steps=15, continuation_policy=policy_for(),
        joint_mode=JointPlanningMode.COMPATIBLE_GIVE_WAY,
    ), **overrides)


def changed_observation(now, own, poses):
    """Injected sensor motion fault at a cycle boundary, not an oracle."""
    snapshot = sensor_for()(now, own, poses)
    if now != 30:
        return snapshot
    heading = pi-radians(12)
    return replace(snapshot, contacts=tuple(
        replace(c, heading_rad=heading, observation=replace(
            c.observation, ground_velocity_mps=(4.5*cos(heading), 4.5*sin(heading)),
        )) for c in snapshot.contacts
    ))


def missing_confirmation(now, own, poses):
    return replace(sensor_for(clear_at={"head": 90})(now, own, poses), clearance=())


def scenarios(root):
    setup = setup_for(root)
    fresh = setup_for(root, water_domain="freshwater", h_over_t=1.5)
    head = vessel("head", (720, 0), (-4.5, 0), pi)
    head2 = vessel("head2", (760, 15), (-4.5, 0), pi)
    crossing = vessel("starboard", (330, -330), (0, 4.5), pi/2)
    port = vessel("port", (330, 330), (0, -4.5), -pi/2)
    no_common = vessel("near", (300, 0), (-4.5, 0), pi)
    return [
        ("legacy_30s_review", setup, config_for(30, 5), (head,), sensor_for(),
         SimulationStatus.REVIEW_HALT),
        ("head_on_30s_rejoin", setup, config_p56(30, 25), (head,),
         sensor_for(clear_at={"head": 90}), SimulationStatus.ROUTE_REJOINED),
        ("head_on_10s_rejoin", setup, config_p56(10, 30), (head,),
         sensor_for(clear_at={"head": 90}), SimulationStatus.ROUTE_REJOINED),
        ("head_on_5s_rejoin", setup, config_p56(5, 40), (head,),
         sensor_for(clear_at={"head": 90}), SimulationStatus.ROUTE_REJOINED),
        ("two_head_on_rejoin", setup, config_p56(30, 25), (head, head2),
         sensor_for(clear_at={"head": 90, "head2": 120}), SimulationStatus.ROUTE_REJOINED),
        ("head_on_and_crossing", setup, config_p56(10, 2), (head, crossing), sensor_for(),
         SimulationStatus.BUDGET_COMPLETE),
        ("mixed_stand_on_review", setup, config_p56(10, 2), (head, port), sensor_for(),
         SimulationStatus.REVIEW_HALT),
        ("joint_no_eligible", setup, config_p56(10, 2), (head, no_common), sensor_for(),
         SimulationStatus.NO_ELIGIBLE),
        ("changed_target_motion", setup, config_p56(30, 3), (head,), changed_observation,
         SimulationStatus.REVIEW_HALT),
        ("lost_active_target", setup, config_p56(30, 3), (head,),
         sensor_for(missing_at={30: ("head",)}), SimulationStatus.REVIEW_HALT),
        ("no_external_confirmation", setup, config_p56(30, 4), (head,), missing_confirmation,
         SimulationStatus.BUDGET_COMPLETE),
        ("history_budget", setup, config_p56(
            10, 2, continuation_policy=policy_for(max_committed_samples=4)
        ), (head,), sensor_for(), SimulationStatus.MONITOR_HALT),
        ("freshwater_recurrent", fresh, config_p56(10, 2), (head,), sensor_for(),
         SimulationStatus.BUDGET_COMPLETE),
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    options = parser.parse_args()
    result = {}
    root = Path(__file__).resolve().parents[1]
    for name, setup, cfg, targets, sensor, expected in scenarios(root):
        outcome = run(setup, cfg, targets, sensor)
        result[name] = compact(outcome) | {
            "expected": expected, "matches": outcome.status == expected,
            "prefix_s": cfg.execution_steps*setup.rollout_config.step_s,
        }
        print(name, outcome.status, outcome.executed[-1].time_s,
              round(outcome.final_cross_track_m, 3), outcome.pending_clearance_ids, flush=True)
    if options.json_out:
        options.json_out.parent.mkdir(parents=True, exist_ok=True)
        options.json_out.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    return 0 if all(item["matches"] for item in result.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
