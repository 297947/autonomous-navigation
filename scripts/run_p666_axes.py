"""Serial synthetic ablation. Only add constraints after a reserve veto."""

import json
from pathlib import Path
from unittest.mock import patch

import casadi as ca

from scripts.run_p665_speed import PADDING, ROLLING, trial
from shipnav.local_planner import nmpc_traffic as nt
from shipnav.local_planner.axis_audit import compare

BASE = Path(__file__).resolve().parents[1] / "results/p665_speed.json"


def retry(strict, records, a, guide, paths, assessment, response, reserve, **kw):
    args = a, guide, paths, assessment, response, reserve
    result = strict(*args, **kw)
    if kw.get("speed_padding_mps") is None:
        return result
    points, it, _ = result
    gaps = nt.verify(a, points, assessment, paths)
    bank = min(kw["channel"].margin(p.state) for p in points)
    if not (bank >= 0 and min(gaps) < reserve):
        return result
    scores = compare(a, guide, paths, points, gaps, reserve)
    cuts = {(r["branch"], s["segment"]): s["screen_axis"] for r in scores for s in r["missed"]}
    if not cuts:
        raise ValueError("missing violated segments")
    row = dict(
        time_s=a.now_s,
        block_s=kw["tail_block"],
        reserve_m=reserve,
        bank_m=bank,
        original_iterations=it,
        branches=scores,
        cuts=len(cuts),
    )
    records.append(row)
    try:
        updated = strict(*args, **kw, extra_axes=cuts)
        points, it, _ = updated
        gaps = nt.verify(a, points, assessment, paths)
        bank = min(kw["channel"].margin(p.state) for p in points)
        row.update(
            iterations=it,
            gaps_m=gaps,
            updated_bank_m=bank,
            verified=bool(bank >= 0 and min(gaps) >= reserve),
        )
    except (ValueError, RuntimeError, ArithmeticError) as exc:
        row.update(verified=False, reason=str(exc).splitlines()[-1])
        raise
    # channel_preview still independently checks the returned solution.
    return updated


def run_case(case):
    from functools import partial

    records = []
    with patch.object(nt, "_solve", partial(retry, nt._solve, records)):
        result = trial(case)
    return dict(retries=records, **result)


def report(runs):
    base = json.loads(BASE.read_text())
    if base["casadi"] != ca.__version__ or base["speed_padding_mps"] != PADDING:
        raise ValueError("mismatched version or padding")
    for case, old, new in zip(ROLLING, base["rolling"], runs, strict=True):
        for r in (old, new):
            if case != (r["distance_m"], r["slow"], r["width_m"]):
                raise ValueError("mismatched case")
        new["baseline"] = {k: old[k] for k in ("end_s", "peak_m", "min_hull_gap_m", "status")}
    return dict(baseline=BASE.name, casadi=ca.__version__, speed_padding_mps=PADDING, rolling=runs)


if __name__ == "__main__":
    print(json.dumps(report([run_case(case) for case in ROLLING]), indent=2, allow_nan=False))
