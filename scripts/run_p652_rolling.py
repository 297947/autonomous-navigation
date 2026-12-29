"""Paired P5.14 benchmark and separate P6.5 reserve diagnostic."""

import json
from dataclasses import replace
from pathlib import Path

import casadi as ca

from scripts.run_p64_servo import RESPONSE
from scripts.run_p514_overtaking import independent

CASES = ("steady", "slow", "turn", "outside")
SAT = replace(RESPONSE, saturated=True)
BASE = Path(__file__).resolve().parents[1] / "results/p514_overtaking.json"


def summarize(row):
    trace = row["servo"]
    return {k: v for k, v in row.items() if k not in ("servo", "actions")} | dict(
        cycles=len(trace),
        rejected=sum(len(c["rejected"]) for c in trace),
        min_expanded_gap_m=min((c["min_gap_m"] for c in trace if "min_gap_m" in c), default=None),
        last_rejections=trace[-1]["rejected"] if trace and "guide" not in trace[-1] else [],
    )


def report(rows):
    archived = json.loads(BASE.read_text())
    return dict(
        casadi=ca.__version__,
        servo=vars(SAT),
        initial_separation_m=140,
        archived_p514={k: {a: b for a, b in archived[k].items() if a != "actions"} for k in CASES},
        strict_initial=summarize(rows["strict"]),
        original_lag_initial=summarize(rows["original"]),
        matched_p514_screen={k: summarize(rows[k]) for k in CASES},
        sensitivity_160m={k: summarize(rows["early_" + k]) for k in ("steady", "slow")},
    )


if __name__ == "__main__":
    rows = {
        "strict": independent("steady", rolling_response=SAT),
        "original": independent("steady", rolling_response=RESPONSE, require_seed_reserve=False),
    }
    for name in CASES:
        rows[name] = independent(name, rolling_response=SAT, require_seed_reserve=False)
    for name in ("steady", "slow"):
        rows["early_" + name] = independent(
            name, rolling_response=RESPONSE, separation_m=160, require_seed_reserve=False
        )
    print(json.dumps(report(rows), indent=2, allow_nan=False))
