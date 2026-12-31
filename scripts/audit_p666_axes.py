"""Read-only comparison for both rejected P6.6.5 grids at the same snapshot."""

import json
from unittest.mock import patch

from scripts.audit_p665_veto import audit, nt
from shipnav.local_planner.axis_audit import compare


def score(args, kw, result):
    a, guide, paths, assessment, _, reserve = args
    gaps = nt.verify(a, result[0], assessment, paths)
    return dict(
        block_s=kw["tail_block"],
        time_s=a.now_s,
        reserve_m=reserve,
        branches=compare(a, guide, paths, result[0], gaps, reserve),
    )


def baseline():
    strict = nt._solve
    cases = []

    def observe(*args, **kw):
        result = strict(*args, **kw)
        if kw.get("speed_padding_mps") is not None:
            cases.append(score(args, kw, result))
        return result

    with patch.object(nt, "_solve", observe):
        audit()
    if [case["block_s"] for case in cases] != [8, 4]:
        raise ValueError("missing baseline solves")
    return cases


if __name__ == "__main__":
    print(json.dumps(baseline(), indent=2, allow_nan=False))
