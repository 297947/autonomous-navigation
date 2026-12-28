"""Reproducible P5.1 synthetic prediction comparison (not real AIS validation)."""

from __future__ import annotations

import argparse
import json
from math import cos, dist, sin, sqrt
from pathlib import Path

from shipnav.local_planner.target_tracking import (
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
)

CONFIG = TrackingConfig(15, 90, 12, 0.1, 0.1, 0.05)
HORIZON_S = (0, 10, 20, 30, 40)


def truth(name: str, t: float) -> Observation:
    if name == "straight":
        return Observation(name, t, (5*t, 0), (5, 0))
    if name == "constant_turn":
        w = 0.03
        return Observation(name, t, (5*sin(w*t)/w, 5*(1-cos(w*t))/w),
                           (5*cos(w*t), 5*sin(w*t)))
    if name == "acceleration":
        # Unmodelled changing speed: a deliberately adverse comparison.
        return Observation(name, t, (5*t + 0.5*0.05*t*t, 0), (5+0.05*t, 0))
    raise ValueError(name)


def run_benchmark() -> dict:
    scenarios = []
    for name in ("straight", "constant_turn", "acceleration"):
        tracker = TargetTracker(CONFIG)
        for t in (0.0, 10.0):
            tracker.ingest(truth(name, t), received_at_s=t)
        predictions = {}
        for model in (MotionModel.CV, MotionModel.CTRV):
            prediction = tracker.predict(name, now_s=10, offsets_s=HORIZON_S, model=model)
            errors = [
                dist(p.position_m, truth(name, p.time_s).position_m) for p in prediction.points
            ]
            predictions[model.value] = {
                "used_model": prediction.used_model.value,
                "endpoint_error_m": errors[-1],
                "mean_displacement_error_m": sum(errors)/len(errors),
                "rmse_m": sqrt(sum(e*e for e in errors)/len(errors)),
                "errors_m": errors,
            }
        scenarios.append({"scenario": name, "models": predictions})
    return {
        "status": "synthetic_analytic_truth_not_real_traffic_validation",
        "observation_times_s": [0, 10],
        "forecast_offsets_s": list(HORIZON_S),
        "initial_speed_mps": 5,
        "constant_turn_course_rate_radps": 0.03,
        "acceleration_mps2": 0.05,
        "scenarios": scenarios,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    output = json.dumps(run_benchmark(), indent=2, allow_nan=False) + "\n"
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(output, encoding="utf-8")
    print(output, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
