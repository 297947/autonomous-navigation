"""Replay P6.6.3 first. Diagnose its final rejected long solve only after halt."""

import json
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import casadi as ca
import scipy

from scripts.run_p663_adaptive import ROLLING, run
from shipnav.local_planner import feasibility as diag
from shipnav.simulation import hybrid_traffic as ht

BASE = Path(__file__).resolve().parents[1] / "results/p663_adaptive.json"
WIDTHS = (140, 200, 300)


def capture(i, baseline):
    captured = []
    strict = ht.channel_preview

    def observe(*args, **kwargs):
        if args[0].now_s == baseline["end_s"]:
            captured.append((args, kwargs))
        return strict(*args, **kwargs)

    d, s, w = ROLLING[i]
    with patch.object(ht, "channel_preview", observe):
        actual = run(
            d, s, hybrid_width_m=w, channel_nmpc=True, long_preview=True, adaptive_preview=True
        )
    if (
        not captured
        or actual["status"] != "review_halt"
        or actual["active"] != ("B",)
        or actual["end_s"] != baseline["end_s"]
        or actual["reason"] != baseline["reason"]
    ):
        raise ValueError("halt replay mismatch")
    return captured[-1]


def analyze(args, kw, *, audit_original=False):
    a, guide, paths, assessment, response, channel = args
    floor = kw["floor"]
    reserve = max(floor, min(diag.nt.verify(a, guide, assessment, paths)))
    rows = []
    for width in WIDTHS:
        row = diag.diagnose(
            *args,
            floor=floor,
            tail_block=kw["tail_block"],
            width=width,
            compare_axes=audit_original and width == channel.width_m,
        )
        row["lp_lower_m"] = diag.geometric_bound(
            a, guide, paths, replace(channel, width_m=width), reserve
        )
        rows.append(row)
    return rows


def report(cases):
    base = json.loads(BASE.read_text())["rolling"]
    results = []
    for fixture, prior, rows in zip(ROLLING, base, cases, strict=True):
        d, s, w = fixture
        if (
            (prior["distance_m"], prior["slow"], prior["width_m"]) != fixture
            or tuple(r["width_m"] for r in rows) != WIDTHS
            or any(r["block_s"] != prior["trace"][-1]["attempts"][-1]["block_s"] for r in rows)
        ):
            raise ValueError("fixture mismatch")
        results.append(
            dict(initial_m=d, slow=s, halt_s=prior["end_s"], original_width_m=w, diagnostics=rows)
        )
    return dict(baseline=BASE.name, casadi=ca.__version__, scipy=scipy.__version__, cases=results)


if __name__ == "__main__":
    base = json.loads(BASE.read_text())["rolling"]
    print(
        json.dumps(
            report([analyze(*capture(i, b), audit_original=b["slow"]) for i, b in enumerate(base)]),
            indent=2,
            allow_nan=False,
        )
    )
