"""Offline reciprocal passage with fixed and residual-triggered execution prefixes."""

import argparse
import json
from dataclasses import asdict, replace
from math import degrees, radians
from pathlib import Path

from scripts.run_p57_reciprocal_colav_benchmark import head_pair
from shipnav.simulation.closed_loop_colav import Phase, SimulationStatus
from shipnav.simulation.reciprocal_colav import FleetConfig, run_reciprocal_colav


def passage(root, fraction, heterogeneous=False):
    cfg = FleetConfig(10, 55, 2, 10, fraction)
    pair = head_pair(root, cfg.execution_steps, cfg.max_cycles, release_at=100,
                     heterogeneous=heterogeneous)
    # Leave room for the entire 100 s lookahead during recovery in both directions.
    box = (-2000, -1200, 2500, 1200)
    specs = tuple(replace(p, setup=replace(
        p.setup, water=replace(p.setup.water, raw_box_m=box)
    )) for p in pair)
    r = run_reciprocal_colav(specs, cfg)
    a, b = r.agents
    refreshes = [asdict(c.refresh) for c in r.cycles if c.refresh]
    clear = [c.start_s for c in r.cycles if all(
        not agent.pending_ids and any(x.accepted for x in agent.clearance)
        for agent in c.agents)]
    passage_time = next((x.time_s for x, y in zip(a.executed, b.executed)
                         if x.state.x_m > y.state.x_m), None)
    passed = passage_time is not None and a.executed[-1].state.x_m > b.executed[-1].state.x_m
    synchronized = [p.time_s for p in a.executed] == [p.time_s for p in b.executed]
    complete = (
        r.status == SimulationStatus.ROUTE_REJOINED and r.event is None
        and passed and bool(clear) and clear[0] >= max(100, passage_time) and bool(refreshes)
        and all(agent.phase == Phase.REJOINED and not agent.pending_ids
                and not agent.active_overtaking_ids for agent in r.agents)
        and all(agent.course_error_rad <= radians(8) and agent.cross_track_m <= 15
                for agent in r.cycles[-1].agents)
    )
    expected = (complete if fraction is not None else
                r.status == SimulationStatus.MONITOR_HALT and r.end_s == 19
                and r.event.reason == "peer_heading_bound_exceeded" and not refreshes)
    return {
        "configuration": asdict(cfg), "synthetic_water_box_m": box,
        "prior_sample_indices": [0, int(heterogeneous)],
        "external_clearance_available_s": 100,
        "status": r.status, "end_s": r.end_s, "cycles": len(r.cycles),
        "event": asdict(r.event) if r.event else None,
        "first_bilateral_clearance_s": clear[0] if clear else None,
        "minimum_committed_hull_gap_m": r.minimum_truth_gap_m,
        "passed_along_route": passed, "synchronized": synchronized,
        "refreshes": refreshes,
        "matches": expected and synchronized and r.minimum_truth_gap_m > 10,
        "agents": [{
            "id": agent.vessel_id, "phase": agent.phase, "pending": agent.pending_ids,
            "peak_cross_track_m": max(abs(p.state.y_m) for p in agent.executed),
            "final_cross_track_m": agent.final_cross_track_m,
            "final_course_error_deg": degrees(trace.course_error_rad),
            "final_position_m": [agent.executed[-1].state.x_m, agent.executed[-1].state.y_m],
        } for agent, trace in zip(r.agents, r.cycles[-1].agents)],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    options = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    results = {}
    for name, fraction, varied in (
        ("fixed", None, False), ("adaptive", 0.6, False), ("varied", 0.6, True)
    ):
        item = passage(root, fraction, varied)
        results[name] = item
        print(name, item["status"], item["end_s"], item["matches"], flush=True)
        if options.json_out:
            options.json_out.parent.mkdir(parents=True, exist_ok=True)
            options.json_out.write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")
    return 0 if all(item["matches"] for item in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
