"""Opt-in segment speed ablation for the original P6.6.3 rolling cases."""

import json
from functools import partial
from pathlib import Path
from unittest.mock import patch

import casadi as ca

from scripts.run_p663_adaptive import ROLLING, SAT, run
from shipnav.simulation import hybrid_traffic as ht

BASE = Path(__file__).resolve().parents[1] / "results/p663_adaptive.json"
PADDING = 0.1


def trial(case):
    d, s, w = case
    preview = partial(ht.channel_preview, speed_padding_mps=PADDING)
    with patch.object(ht, "channel_preview", preview):
        row = run(
            d, s, hybrid_width_m=w, channel_nmpc=True, long_preview=True, adaptive_preview=True
        )
    for step in row["trace"]:
        if step.get("mode") == "long_preview" and not (
            step["min_gap_m"] >= step["reserve_m"] >= step["preferred_m"] and step["bank_m"] >= 0
        ):
            raise ValueError("unverified preview")
    return dict(width_m=w, **row)


def report():
    baseline = json.loads(BASE.read_text())
    if baseline["casadi"] != ca.__version__ or baseline["servo"] != vars(SAT):
        raise ValueError("baseline version or servo mismatch")
    rows = []
    for case, old in zip(ROLLING, baseline["rolling"], strict=True):
        if case != (old["distance_m"], old["slow"], old["width_m"]):
            raise ValueError("mismatched rolling scenario")
        keys = ("status", "end_s", "peak_m", "min_hull_gap_m")
        rows.append(dict(baseline={k: old[k] for k in keys}, **trial(case)))
    return dict(
        baseline=BASE.name,
        casadi=ca.__version__,
        servo=vars(SAT),
        speed_padding_mps=PADDING,
        rolling=rows,
    )


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, allow_nan=False))
