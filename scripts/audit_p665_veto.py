"""Observe the two numeric vetoes without changing their decision."""

import json
from pathlib import Path
from unittest.mock import patch

from scripts.run_p665_speed import ROLLING, trial
from shipnav.local_planner import nmpc_traffic as nt

BASE = Path(__file__).resolve().parents[1] / "results/p665_speed.json"


def audit():
    rows = []
    strict = nt._solve

    def observe(a, guide, paths, assessment, response, reserve, **kw):
        result = strict(a, guide, paths, assessment, response, reserve, **kw)
        if kw.get("speed_padding_mps") is not None:
            points, iterations, _ = result
            channel = kw["channel"]
            gaps = nt.verify(a, points, assessment, paths)
            rows.append(
                dict(
                    time_s=a.now_s,
                    block_s=kw["tail_block"],
                    iterations=iterations,
                    bank_m=min(channel.margin(p.state) for p in points),
                    gaps_m=gaps,
                    reserve_m=reserve,
                    gap_surplus_m=min(gaps) - reserve,
                )
            )
        return result

    with patch.object(nt, "_solve", observe):
        replay = trial(ROLLING[-1])
    baseline = json.loads(BASE.read_text())["rolling"][-1]
    if json.loads(json.dumps(replay)) != {k: v for k, v in baseline.items() if k != "baseline"}:
        raise ValueError("changed rolling trace")
    return dict(source=BASE.name, identical_trace=True, solves=rows)


if __name__ == "__main__":
    print(json.dumps(audit(), indent=2, allow_nan=False))
