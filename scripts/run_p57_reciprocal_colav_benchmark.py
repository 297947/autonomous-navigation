"""P5.7 reciprocal MMG fleet simulation fixtures: all outcomes research-only."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from math import pi, radians
from pathlib import Path

from scripts.run_p54_trajectory_benchmark import ENCOUNTER_CONFIG, fixture
from scripts.run_p55_closed_loop_benchmark import config_for, sensor_for, tracking_for
from scripts.run_p56_joint_colav_benchmark import policy_for
from shipnav.local_planner.trajectory_planner import JointPlanningMode, RouteReference
from shipnav.schemas.navigation import ShipState
from shipnav.simulation.closed_loop_colav import SimulationSetup, SimulationStatus
from shipnav.simulation.reciprocal_colav import (
    FleetConfig,
    FleetParticipant,
    run_reciprocal_colav,
)


def fleet_sensor(*, clear_at=None, independently_clear=(), missing_at=None,
                 position_bound=12, heading_bound=radians(12), biased_at=None, stale_at=None):
    base = sensor_for(clear_at=clear_at, independently_clear=independently_clear,
                      missing_at=missing_at, biased_at=biased_at, stale_at=stale_at)

    def sense(now, own, poses):
        snapshot = base(now, own, poses)
        return replace(snapshot, contacts=tuple(replace(
            c, position_error_bound_m=position_bound, heading_error_bound_rad=heading_bound,
            source_reference="synthetic reciprocal fleet forecast residual assumptions",
        ) for c in snapshot.contacts))
    return sense


def setup_for_actor(root, name, position, heading, route, *, profile_id=None,
                    sample_index=0, water_domain="seawater", h_over_t=None,
                    horizon=100, speed=None):
    args = fixture(root, horizon_s=horizon, water_domain=water_domain, h_over_t=h_over_t,
                   profile_id=profile_id or f"fleet_{name}", sample_count=2,
                   sample_index=sample_index)
    del args["traffic_snapshot_complete"]
    initial = ShipState(x_m=position[0], y_m=position[1], heading_rad=heading,
                        surge_mps=args["profile"].nominal_speed_mps if speed is None else speed)
    return SimulationSetup(**(args | {
        "own_id": name, "initial": initial, "route": RouteReference(tuple(route)),
        "water": replace(args["water"], raw_box_m=(-650, -650, 1600, 650)),
    }))


def actor(setup, prefix, cycles, sensor, *, continue_episode=True, **overrides):
    policy = policy_for(
        max_target_heading_change_rad=radians(65),
        max_target_course_change_rad=radians(70), max_target_speed_change_mps=1.8,
        max_target_innovation_m=15, max_observation_gap_s=30,
    ) if continue_episode else None
    cfg = replace(config_for(
        prefix, cycles, continuation_policy=policy,
        joint_mode=JointPlanningMode.COMPATIBLE_GIVE_WAY,
    ), **overrides)
    return FleetParticipant(setup, cfg, tracking_for(setup), ENCOUNTER_CONFIG, sensor)


def head_pair(root, prefix, cycles, *, separation=720, release_at=None,
              position_bound=12, heading_bound=radians(12), heterogeneous=False, **overrides):
    first = setup_for_actor(root, "A", (0, 0), 0, ((0, 0), (1500, 0)))
    second = setup_for_actor(root, "B", (separation, 0), pi,
                             ((separation, 0), (-900, 0)),
                             sample_index=1 if heterogeneous else 0)
    s1 = fleet_sensor(clear_at={} if release_at is None else {"B": release_at},
                      position_bound=position_bound, heading_bound=heading_bound)
    s2 = fleet_sensor(clear_at={} if release_at is None else {"A": release_at},
                      position_bound=position_bound, heading_bound=heading_bound)
    return (actor(first, prefix, cycles, s1, **overrides),
            actor(second, prefix, cycles, s2, **overrides))


def parallel_fleet(root, prefix=5, cycles=2, *, count=2, water_domain="seawater",
                   h_over_t=None, sensors=None):
    names = tuple("ABC"[:count])
    return tuple(actor(
        setup_for_actor(root, name, (0, 250*(i-1)), 0,
                        ((0, 250*(i-1)), (1500, 250*(i-1))),
                        sample_index=i % 2, horizon=20,
                        water_domain=water_domain, h_over_t=h_over_t),
        prefix, cycles, (sensors or {}).get(name, fleet_sensor(
            independently_clear=tuple(n for n in names if n != name))),
    ) for i, name in enumerate(names))


def scenarios(root):
    cfg = FleetConfig(5, 4, 3, 10)
    short = FleetConfig(5, 2, 3, 10)
    missing = fleet_sensor(independently_clear=("A",), missing_at={5: ("A",)})
    biased = fleet_sensor(independently_clear=("A",), biased_at={0: ("A",)},
                         position_bound=2)
    return (
        ("reciprocal_head_on", head_pair(root, 5, 4, heterogeneous=True),
         cfg, SimulationStatus.BUDGET_COMPLETE),
        ("long_prefix_heading_residual", head_pair(root, 10, 4),
         FleetConfig(10, 4, 3, 10), SimulationStatus.MONITOR_HALT),
        ("heterogeneous_three_vessel_tracking", parallel_fleet(root, count=3),
         short, SimulationStatus.BUDGET_COMPLETE),
        ("freshwater_shallow_tracking", parallel_fleet(
            root, water_domain="freshwater", h_over_t=1.5),
         short, SimulationStatus.BUDGET_COMPLETE),
        ("missing_peer_observation", parallel_fleet(root, sensors={"B": missing}),
         short, SimulationStatus.REVIEW_HALT),
        ("biased_peer_forecast", parallel_fleet(root, sensors={"B": biased}),
         short, SimulationStatus.MONITOR_HALT),
        ("initial_overlap", head_pair(root, 5, 4, separation=40),
         cfg, SimulationStatus.MONITOR_HALT),
        ("close_head_on_no_candidate", head_pair(root, 5, 4, separation=300),
         cfg, SimulationStatus.NO_ELIGIBLE),
    )


def compact(result):
    return {
        "status": result.status, "reason": result.reason, "end_s": result.end_s,
        "minimum_truth_gap_m": result.minimum_truth_gap_m,
        "event": None if result.event is None else asdict(result.event),
        "agents": [{
            "id": a.vessel_id, "profile_id": a.profile_id, "phase": a.phase,
            "pending_ids": a.pending_ids, "active_overtaking_ids": a.active_overtaking_ids,
            "final_cross_track_m": a.final_cross_track_m,
            "executed_steps": len(a.executed)-1,
            "trajectory": [{
                "time_s": p.time_s, "x_m": p.state.x_m, "y_m": p.state.y_m,
                "heading_rad": p.state.heading_rad, "rudder_rad": p.actuators.rudder_rad,
                "shaft_rps": p.actuators.shaft_rps,
            } for p in (a.executed[i] for i in sorted(
                set(range(0, len(a.executed), 5)) | {len(a.executed)-1}))],
        } for a in result.agents],
        "cycles": [asdict(c) for c in result.cycles],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    options = parser.parse_args()
    result = {}
    root = Path(__file__).resolve().parents[1]
    for name, participants, cfg, expected in scenarios(root):
        outcome = run_reciprocal_colav(participants, cfg)
        result[name] = compact(outcome) | {
            "expected": expected, "matches": outcome.status == expected,
            "profiles": [{
                "actor": p.setup.own_id,
                "profile_id": p.setup.profile.profile_id,
                "evidence_status": p.setup.profile.evidence_status,
                "loading": asdict(p.setup.profile.loading),
                "nominal_speed_mps": p.setup.profile.nominal_speed_mps,
                "nominal_shaft_rate_rps": p.setup.profile.nominal_shaft_rate_rps,
                "resistance_h_over_t": p.setup.profile.resistance_h_over_t,
                "hull_derivatives": asdict(p.setup.profile.backend.hull_derivatives),
                "source_references": p.setup.profile.source_references,
            } for p in participants],
            "configuration": asdict(cfg),
        }
        print(name, outcome.status, outcome.end_s, outcome.reason, flush=True)
    if options.json_out:
        options.json_out.parent.mkdir(parents=True, exist_ok=True)
        options.json_out.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    return 0 if all(item["matches"] for item in result.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
