"""Compare fixed and screen directions on identical replay bodies."""

from math import atan2, degrees, hypot, isclose

import numpy as np

from shipnav.local_planner import dynamic_domain as dd
from shipnav.local_planner import nmpc_traffic as nt


def compare(a, guide, paths, points, gaps, reserve):
    seed, own = nt.path_for(a, guide), nt.path_for(a, points)
    shape = a.domain.extents(a.limits.ground_speed_max_mps, condition_id=a.condition_id)
    cfg = a.screen_config
    rows = []
    for j, (peer, minimum) in enumerate(zip(paths, gaps, strict=True)):
        scores = []
        for i, (x, y) in enumerate(zip(own.states[:-1], own.states[1:], strict=True)):
            b, c = peer.states[i : i + 2]
            speed = max(
                hypot(*x.ground_velocity_mps),
                hypot(*y.ground_velocity_mps),
                hypot(*np.subtract(y.position_m, x.position_m)) / (y.time_s - x.time_s),
            )
            extent = a.domain.extents(speed, condition_id=a.condition_id)
            left = dd._segment_body(x, y, extent, own.hull, cfg, expanded=True)
            right = dd._segment_body(
                b, c, dd.BodyExtents.hull(peer.hull), peer.hull, cfg, expanded=True
            )
            if left is None or right is None:
                raise ValueError("missing uncertainty")
            gap, axis = max(dd._segment_axis_gaps(left, right), key=lambda pair: pair[0])
            fixed, _ = nt.plane(seed, peer, i, shape, cfg)
            projected = min(
                np.subtract(t.position_m, u.position_m) @ fixed for t, u in ((b, x), (c, y))
            )
            same = projected - left.support_m(tuple(fixed)) - right.support_m(tuple(-fixed))
            scores.append(
                dict(
                    segment=i,
                    time_s=x.time_s,
                    screen_m=gap,
                    fixed_m=float(same),
                    screen_axis=axis,
                    screen_deg=degrees(atan2(axis[1], axis[0])),
                    fixed_deg=degrees(atan2(fixed[1], fixed[0])),
                )
            )
        worst = min(scores, key=lambda s: s["screen_m"])
        if not isclose(worst["screen_m"], minimum, rel_tol=0, abs_tol=1e-8):
            raise ValueError("replay screen mismatch")
        rows.append(
            dict(
                branch=j,
                worst=worst,
                minimum_fixed_m=min(r["fixed_m"] for r in scores),
                missed=[s for s in scores if s["screen_m"] < reserve],
            )
        )
    return rows
