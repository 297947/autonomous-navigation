"""Compare independent P5.11 with explicit two-party finite-set scenario MPC."""

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path

from scripts.run_p511_mixed_fleet import CONFIG, cases, pair
from shipnav.simulation.closed_loop_colav import SimulationStatus
from shipnav.simulation.reciprocal_colav import run_reciprocal_colav


def run(name, cooperative):
    cfg = replace(CONFIG, cooperative_mpc=cooperative)
    specs = pair(*cases()[name], cfg=cfg)
    result = run_reciprocal_colav(specs, cfg)
    rows = []
    for cycle in result.cycles:
        a, b = cycle.agents
        if a.contract != b.contract:
            raise RuntimeError("one-sided contract")
        rows.append({
            "start_s": cycle.start_s, "end_s": cycle.end_s,
            "local_status": [a.plan_status, b.plan_status],
            "local_preference": [a.preferred_candidate_id, b.preferred_candidate_id],
            "agreement": asdict(a.contract) if a.contract else None,
            "min_gap_m": cycle.minimum_truth_gap_m,
            "refresh": cycle.refresh.reason if cycle.refresh else None,
        })
    if cooperative:
        if (not rows[0]["agreement"] or result.end_s <= 0
                or result.minimum_truth_gap_m <= cfg.minimum_truth_hull_gap_m
                or result.status in (SimulationStatus.REPLAY_HALT, SimulationStatus.MONITOR_HALT)):
            raise RuntimeError("cooperative prefix regression")
        if name == "crossing" and result.status != SimulationStatus.ROUTE_REJOINED:
            raise RuntimeError("crossing recovery regression")
        if name == "overtaking" and (result.status != SimulationStatus.REVIEW_HALT
                                     or result.end_s != 15 or result.event.vessel_id != "A"):
            raise RuntimeError("overtaking review baseline changed")
    elif result.status != SimulationStatus.NO_ELIGIBLE or result.end_s != 0:
        raise RuntimeError("independent baseline changed")
    return {
        "status": result.status, "end_s": result.end_s,
        "event": asdict(result.event) if result.event else None,
        "route_rejoined": result.status == SimulationStatus.ROUTE_REJOINED,
        "min_committed_gap_m": result.minimum_truth_gap_m if result.end_s else None,
        "cycles": rows,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path, required=True)
    args = parser.parse_args()
    report = {}
    for name in ("overtaking", "crossing"):
        report[name] = {"independent": run(name, False), "cooperative": run(name, True)}
        print(name, report[name]["cooperative"]["status"], flush=True)
    args.json_out.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
