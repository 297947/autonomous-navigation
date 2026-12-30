"""Reproduce the rolling halt before offline diagnostics at frozen states."""

import json
from pathlib import Path
from unittest.mock import patch

from scripts.run_p666_axes import ROLLING, nt, run_case
from shipnav.local_planner.halt_probe import ca, multistart, probe, stress

BASE = Path(__file__).resolve().parents[1] / "results/p666_axes.json"


def capture():
    strict = nt._solve
    attempts = []
    accepted = []

    def observe(*args, **kw):
        if kw.get("speed_padding_mps") is None:
            return strict(*args, **kw)
        attempts.append((args, kw))
        result = strict(*args, **kw)
        if kw.get("extra_axes"):
            accepted.append((args, kw, result))
        return result

    with patch.object(nt, "_solve", observe):
        actual = run_case(ROLLING[-1])
    baseline = json.loads(BASE.read_text())["rolling"][-1]
    if json.loads(json.dumps(actual)) != {k: v for k, v in baseline.items() if k != "baseline"}:
        raise ValueError("changed rolling trace")
    halted = [(args, kw) for args, kw in attempts if args[0].now_s == actual["end_s"]]
    if len(accepted) != 1 or [kw["tail_block"] for _, kw in halted] != [8, 4]:
        raise ValueError("unexpected solve schedule")
    return accepted[0], halted


def report(earlier, halted):
    args, kw, _ = earlier
    tests = [stress(*earlier, extra) for extra in (0.0, 0.002, 0.003, 0.01, 0.02, 0.1)]
    rows = []
    for current, options in halted:
        horizons = (60, 80, 90, 95, 99, 100) if options["tail_block"] == 4 else (100,)
        rows.append(
            dict(
                time_s=current[0].now_s,
                block_s=options["tail_block"],
                original_centered=options["center_guess"],
                phase_one=[probe(current, options, h) for h in horizons],
                strict=[
                    multistart(current, options, earlier, mode) for mode in ("alternate", "shifted")
                ],
            )
        )
    return dict(
        baseline=BASE.name,
        identical_trace=True,
        casadi=ca.__version__,
        preview_time_s=args[0].now_s,
        speed_padding_mps=kw["speed_padding_mps"],
        uncertainty=tests,
        halted=rows,
    )


if __name__ == "__main__":
    print(json.dumps(report(*capture()), indent=2, allow_nan=False))
