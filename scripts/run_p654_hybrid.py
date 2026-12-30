"""Matched straight-following and constrained lateral trials."""

import json
from pathlib import Path

import casadi as ca

from scripts.run_p653_following import CASES as BASE_CASES
from scripts.run_p653_following import SAT, run

BASE = Path(__file__).resolve().parents[1] / "results/p653_following.json"
CASES = [(d, slow, 200) for d, slow in BASE_CASES] + [
    (d, slow, w) for d, slow in [(300, False), (400, True)] for w in (140, 300)
]


def summarize(row, width, baseline):
    trace = row["trace"]
    accepted = [t for t in trace if "mode" in t]
    lateral = [t for t in accepted if t["mode"] == "lateral"]
    return dict(
        width_m=width,
        baseline_end_s=baseline["end_s"],
        baseline_reason=baseline["reason"],
        first_lateral_s=next((t["time_s"] for t in lateral), None),
        first_scaled_s=next((t["time_s"] for t in lateral if t["shaft_scale"] < 1), None),
        min_bank_m=min((t["bank_m"] for t in accepted), default=None),
        min_surplus_m=min((t["min_gap_m"] - t["reserve_m"] for t in accepted), default=None),
        **row,
    )


def report(rows):
    base = json.loads(BASE.read_text())
    lookup = {(r["distance_m"], r["slow"]): r for r in base["runs"]}
    results = []
    for row, (d, slow, width) in zip(rows, CASES, strict=True):
        if (row["distance_m"], row["slow"]) != (d, slow):
            raise ValueError("case order mismatch")
        results.append(summarize(row, width, lookup[d, slow]))
    return dict(
        casadi=ca.__version__,
        servo=vars(SAT),
        baseline=BASE.name,
        synthetic_potential_risk=True,
        cycles_limit=24,
        slow_at_s=35,
        leader_mps=[2.5, 2.0],
        runs=results,
    )


if __name__ == "__main__":
    rows = [run(d, slow, hybrid_width_m=w) for d, slow, w in CASES]
    print(json.dumps(report(rows), allow_nan=False, indent=2))
