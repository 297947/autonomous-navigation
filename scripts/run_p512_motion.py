"""P5.12 counterfactual MMG replay. No commands are committed."""

import argparse
import json
from dataclasses import replace
from math import dist
from pathlib import Path
from statistics import fmean

from scripts.run_p511_mixed_fleet import cases, pair
from shipnav.local_planner.motion_ensemble import MotionBank, aggregate_screen, screen_modes
from shipnav.local_planner.target_tracking import IngestStatus, Observation
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.local_planner.trajectory_planner import _vessel_path
from shipnav.simulation.reciprocal_colav import _decide, _initialize


def replay(observer, own, target, evidence):
    s = observer.spec.setup
    bank = MotionBank(observer.spec.tracking, sigma_m=1.0, discount=0.8)
    rows = []
    for t in range(0, 61, 10):
        sample = target[t]
        state = sample.state
        report = Observation("A", sample.time_s, (state.x_m, state.y_m),
                             sample.ground_velocity_mps, evidence.hull)
        if sample.time_s != t or bank.ingest(report, received_at_s=t) != IngestStatus.ACCEPTED:
            raise RuntimeError("invalid replay clock or report")
        f = bank.predict("A", now_s=t, offsets_s=range(41))
        path = _vessel_path(own[t:t+41], "B", s.domain, s.rollout_config, t)
        bound = evidence.states[0]
        modes = screen_modes(
            path, {"A": f}, expected_ids={"A"}, domain=s.domain, condition_id=s.condition_id,
            now_s=t, config=replace(s.screen_config, horizon_s=40),
            bounds={"A": (state.heading_rad, bound.heading_error_bound_rad,
                           bound.position_error_bound_m)},
        )["A"]
        row = {"t_s": t, "turn_weight": f.turn_weight, "screens": modes,
               "both_clear": aggregate_screen({"A": modes}) == ScreenStatus.NO_NOMINAL_CONFLICT}
        # Future samples enter only the scoring step.
        for lead in (10, 40):
            truth = target[t+lead].state
            xy = (truth.x_m, truth.y_m)
            row[f"error_{lead}s_m"] = {
                "cv": dist(xy, f.cv.points[lead].position_m),
                "ctrv_with_fallback": dist(xy, f.turn.points[lead].position_m),
                "dma": dist(xy, f.positions_m[lead]),
                "finite_dma": dist(xy, f.finite_turn_positions(10)[lead]),
            }
        rows.append(row)
    means = {k: {m: fmean(r[k][m] for r in rows) for m in rows[0][k]}
             for k in ("error_10s_m", "error_40s_m")}
    return {"mean": means, "epochs": rows}


def benchmark(name):
    a, b = map(_initialize, pair(*cases()[name]))
    poses = (a.pose(0), b.pose(0))
    da, db = (_decide(agent, poses, 0) for agent in (a, b))
    if not da.complete or not db.complete or da.chosen is None or db.chosen is not None:
        raise RuntimeError("P5.11 initial decisions changed")

    def hold(decision):
        return next(c.rollout for c in decision.plan.candidates if c.intent.candidate_id == "hold")

    return {
        "initial_status_B": db.plan.status, "proposal_A": da.chosen.intent.candidate_id,
        "committed_steps": 0,
        "proposal": replay(b, hold(db), da.chosen.rollout, db.contacts[0].path),
        "hold": replay(b, hold(db), hold(da), db.contacts[0].path),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path, required=True)
    args = parser.parse_args()
    report = {name: benchmark(name) for name in ("crossing", "overtaking")}
    args.json_out.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
