"""P5.9 bounded straight-waterway experiments on the P5.8 variable-prior pair."""

import argparse
import json
from dataclasses import asdict, replace
from math import radians
from pathlib import Path

from scripts.run_p57_reciprocal_colav_benchmark import head_pair
from shipnav.local_planner.trajectory_planner import StraightCorridor
from shipnav.simulation.closed_loop_colav import Phase, SimulationStatus
from shipnav.simulation.reciprocal_colav import FleetConfig, run_reciprocal_colav


def corridor_pair(root, half_width, extra_angles_deg=()):
    corridor = StraightCorridor((-2000, 0), (2500, 0), half_width, half_width)
    participants = []
    for participant in head_pair(root, 10, 55, release_at=100, heterogeneous=True):
        setup = participant.setup
        water = replace(setup.water, raw_box_m=(-2000, -1200, 2500, 1200), corridor=corridor)
        config = setup.rollout_config
        angles = tuple(radians(v) for v in extra_angles_deg)
        offsets = (0, *angles, *(v for v in config.heading_offsets_rad if v != 0))
        rollout = replace(config, heading_offsets_rad=offsets)
        participants.append(replace(participant, setup=replace(
            setup, water=water, rollout_config=rollout,
        )))
    return tuple(participants)


def evaluate(root, half_width, extra_angles_deg, expected):
    specs = corridor_pair(root, half_width, extra_angles_deg)
    cfg = FleetConfig(10, 55, 2, 10, 0.6)
    result = run_reciprocal_colav(specs, cfg)
    metrics = []
    for spec, agent in zip(specs, result.agents):
        s = spec.setup
        padding = (s.domain.hull.bounding_radius_m + s.water.additional_clearance_m
                   + s.rollout_config.position_error_bound_m)
        points = [(p.state.x_m, p.state.y_m) for p in agent.executed]
        metrics.append({
            "id": agent.vessel_id, "phase": agent.phase,
            "peak_cross_track_m": max(abs(y) for _, y in points),
            "final_cross_track_m": agent.final_cross_track_m,
            "padded_corridor_margin_m": s.water.corridor.margin_m(points, padding),
            "padding_m": padding,
        })
    a, b = result.agents
    passed_at = next((x.time_s for x, y in zip(a.executed, b.executed)
                      if x.state.x_m > y.state.x_m), None)
    clear_at = next((c.start_s for c in result.cycles if all(
        not t.pending_ids and any(e.accepted for e in t.clearance) for t in c.agents)), None)
    ok = (result.status == expected and result.minimum_truth_gap_m > cfg.minimum_truth_hull_gap_m
          and all(m["padded_corridor_margin_m"] > 0 for m in metrics)
          and [p.time_s for p in a.executed] == [p.time_s for p in b.executed])
    if expected == SimulationStatus.ROUTE_REJOINED:
        ok = (ok and passed_at is not None and clear_at is not None
              and passed_at <= clear_at and clear_at >= 100
              and all(t.phase == Phase.REJOINED and not t.pending_ids for t in result.agents)
              and all(m["peak_cross_track_m"] < 100 for m in metrics))
    else:
        ok = ok and result.event is not None and result.event.reason == "no_local_preference"
    return {
        "width_m": 2*half_width, "additional_angles_deg": extra_angles_deg,
        "status": result.status, "end_s": result.end_s, "passed_at_s": passed_at,
        "first_bilateral_clearance_s": clear_at, "minimum_hull_gap_m": result.minimum_truth_gap_m,
        "event": asdict(result.event) if result.event else None,
        "agents": metrics, "matches": ok,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    results = {}
    for name, width, angles, expected in (
        ("coarse", 400, (), SimulationStatus.NO_ELIGIBLE),
        ("narrow", 200, (-10, -20), SimulationStatus.NO_ELIGIBLE),
        ("refined", 400, (-10, -20), SimulationStatus.ROUTE_REJOINED),
    ):
        item = evaluate(root, width/2, angles, expected)
        results[name] = item
        print(name, item, flush=True)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")
    return 0 if all(item["matches"] for item in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
