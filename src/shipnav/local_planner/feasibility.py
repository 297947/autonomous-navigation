"""Offline phase-I diagnostics. The public result contains only scalar summaries."""

from dataclasses import replace

import casadi as ca
import numpy as np

from shipnav.local_planner import nmpc_traffic as nt
from shipnav.local_planner.channel import SOLVE_BUFFER_M
from shipnav.local_planner.colregs import EncounterType

BRANCHES = ("cv", "negative_turn", "positive_turn", "slowdown")


def summarize(excess, reserve):
    """Worst signed residual per branch above the exact optimizer threshold."""
    table = np.asarray(excess, dtype=float).reshape(100, 4, 2).max(axis=2)
    if not np.isfinite(table).all():
        raise ValueError("invalid residuals")
    rows = {}
    for name, values in zip(BRANCHES, table.T, strict=True):
        i = int(values.argmax())
        rows[name] = dict(
            segment_start_s=i,
            peak_excess_m=float(values[i]),
            violated_segments=int((values > 1e-5).sum()),
        )
    worst = float(table.max())
    return dict(
        branches=rows,
        worst_excess_m=worst,
        excess_without_reserve_m=worst - reserve,
        excess_without_reserve_or_buffer_m=worst - reserve - 0.1,
    )


def diagnose(
    a, guide, paths, assessment, response, channel, *, floor, tail_block, width, compare_axes=False
):
    """Keep physics and banks hard. Relax only fixed traffic planes, never dispatch."""
    if (
        assessment.encounter != EncounterType.OVERTAKING
        or len(paths) != 4
        or len(guide) != 101
        or a.rollout_config.step_s != 1
    ):
        raise ValueError("expected 100 s overtaking fixture with four branches")
    reserve = max(floor, min(nt.verify(a, guide, assessment, paths)))
    strip = replace(channel, width_m=width)
    row = dict(
        width_m=width,
        block_s=tail_block,
        reserve_m=reserve,
        guide_bank_margin_m=min(strip.margin(p.state) for p in guide),
        status="diagnostic_only",
    )
    if strip.margin(a.initial) < 0:
        return row | dict(reason="initial channel violation")
    problem = nt._build_problem(
        a,
        guide,
        paths,
        assessment,
        response,
        reserve,
        channel=strip,
        tail_block=tail_block,
        center_guess=True,
        diagnostic=True,
    )
    row["guide_planes"] = guide_excess(problem, reserve)
    try:
        sol = problem.opti.solve()
        if not sol.stats()["success"]:
            raise RuntimeError("unsuccessful diagnostic solve")
        residual = sol.value(ca.vertcat(*problem.excess))
        row.update(
            summarize(residual, reserve),
            iterations=sol.stats()["iter_count"],
            slack_m=float(sol.value(problem.slack)),
        )
    except (ValueError, RuntimeError, ArithmeticError) as exc:
        return row | dict(reason=str(exc).splitlines()[-1])
    # Numeric replay is used solely to report the original, unrelaxed screens.
    state = a.initial
    actual = problem.initial[6:, 0]
    points = [guide[0]]
    try:
        for i, cmd in enumerate(sol.value(problem.commands).T, 1):
            state, actual = nt.numeric_step(problem.model, state, actual, cmd, response, a.limits)
            points.append(
                nt.tp.RolloutPoint(
                    a.now_s + i, state, nt.tp._ground(state), nt.tp.Actuators(*actual)
                )
            )
        if compare_axes:
            # Same numeric trajectory and reserve. Only the fixed directions change.
            xy = np.array([[p.state.x_m, p.state.y_m, p.state.heading_rad] for p in points]).T
            replay = problem.initial.copy()
            replay[:3] = xy
            replay[2] = np.unwrap(replay[2])
            evaluate = ca.Function("original_axes", [problem.states], [ca.vertcat(*problem.excess)])
            updated = nt._build_problem(
                a,
                points,
                paths,
                assessment,
                response,
                reserve,
                channel=strip,
                tail_block=tail_block,
                diagnostic=True,
            )
            row["original_axes_replay"] = summarize(evaluate(replay), reserve)
            row["updated_axes_replay"] = guide_excess(updated, reserve)
            row.update(segment_scan(a, guide, points, paths, reserve))
        row["bank_margin_m"] = min(strip.margin(p.state) for p in points)
        row["bank_buffer_m"] = SOLVE_BUFFER_M
        gap = min(nt.verify(a, points, assessment, paths))
        row.update(replay_gap_m=gap, reserve_shortfall_m=max(0.0, reserve - gap))
    except (ValueError, RuntimeError, ArithmeticError) as exc:
        row["replay_veto"] = str(exc).splitlines()[-1]
    return row


def geometric_bound(a, guide, paths, channel, reserve, *, segment_speed=False):
    """LP outer relaxation. A positive optimum rules out the fixed planes."""
    from scipy.optimize import linprog
    from scipy.sparse import coo_matrix

    own = nt.path_for(a, guide)
    shape = a.domain.extents(a.limits.ground_speed_max_mps, condition_id=a.condition_id)
    # Keep guide axes at the limit. For variable sizing, zero speed gives
    # a lower support and angular radius for every admissible speed.
    lower = a.domain.extents(0.0, condition_id=a.condition_id) if segment_speed else shape
    radius = min(lower.fore_m, lower.aft_m, lower.port_m, lower.starboard_m)
    minimum = radius + lower.radius_m * a.rollout_config.heading_error_bound_rad
    count = len(guide)
    normal = np.array([-np.sin(channel.heading), np.cos(channel.heading)])
    x0 = np.array([a.initial.x_m, a.initial.y_m])
    rows, cols, values, rhs = [], [], [], []

    def add(coefs, b):
        for k, v in coefs:
            rows.append(len(rhs))
            cols.append(k)
            values.append(v)
        rhs.append(b)

    def xy(i, axis):
        return [(2 * i, axis[0]), (2 * i + 1, axis[1])]

    angles = np.arange(8) * np.pi / 4
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    for i in range(count - 1):
        for axis in directions:
            add(xy(i + 1, axis) + xy(i, -axis), a.limits.ground_speed_max_mps)
        for axis in (normal, -normal):
            add(xy(i + 1, axis), channel.disk_limit - SOLVE_BUFFER_M + axis @ channel.start)
        for path in paths:
            axis, bound = nt.plane(own, path, i, shape, a.screen_config)
            for j in (i, i + 1):
                add(xy(j, axis) + [(2 * count, -1.0)], bound - 0.1 - reserve - minimum)
    objective = np.zeros(2 * count + 1)
    objective[-1] = 1
    bounds = [(v, v) for v in x0] + [(None, None)] * (2 * count - 2) + [(0, None)]
    matrix = coo_matrix((values, (rows, cols)), shape=(len(rhs), len(objective)))
    sol = linprog(objective, A_ub=matrix, b_ub=rhs, bounds=bounds, method="highs")
    if not sol.success:
        raise ValueError("geometry LP failed")
    return float(sol.fun)


def guide_excess(problem, reserve):
    """Evaluate the P5 guide on the actual CasADi inequalities, before solving."""
    evaluate = ca.Function("plane_excess", [problem.states], [ca.vertcat(*problem.excess)])
    return summarize(evaluate(problem.initial), reserve)


def segment_scan(a, guide, points, paths, reserve):
    """Re-score the replay on a one-degree grid plus both earlier axes."""
    from math import tau

    cfg = a.screen_config
    shape = a.domain.extents(a.limits.ground_speed_max_mps, condition_id=a.condition_id)
    original = nt.path_for(a, guide)
    own = nt.path_for(a, points)
    angles = np.deg2rad(np.arange(360))
    grid = np.column_stack((np.cos(angles), np.sin(angles)))

    def smooth(v):
        return np.hypot(v, 0.001)

    residuals, sized_fixed, sized_scan = [], [], []
    for i, (x, y) in enumerate(zip(own.states[:-1], own.states[1:], strict=True)):
        # Repeat the independent screen's endpoint and chord speed rule on
        # the same trajectory, preserving the exact original axis candidates.
        speed = max(
            np.hypot(*x.ground_velocity_mps),
            np.hypot(*y.ground_velocity_mps),
            np.linalg.norm(np.subtract(y.position_m, x.position_m)) / (y.time_s - x.time_s),
        )
        sized = a.domain.extents(float(speed), condition_id=a.condition_id)
        turn = smooth((y.heading_rad - x.heading_rad + tau / 2) % tau - tau / 2)
        body = nt._segment_body(x, y, shape, own.hull, cfg, expanded=True)
        if body is None:
            raise ValueError("unknown own uncertainty")
        for path in paths:
            b, c = path.states[i : i + 2]
            target = nt._segment_body(
                b, c, nt.BodyExtents.hull(path.hull), path.hull, cfg, expanded=True
            )
            if target is None:
                raise ValueError("unknown target uncertainty")
            axes = np.vstack(
                (
                    grid,
                    nt.plane(original, path, i, shape, cfg)[0],
                    nt.plane(own, path, i, shape, cfg)[0],
                )
            )
            bound = np.minimum(axes @ b.position_m, axes @ c.position_m) - np.array(
                [target.support_m(tuple(-v)) for v in axes]
            )
            bound -= body.padding_m + cfg.separation_tolerance_m + reserve + 0.1
            u, v = axes @ x.position_m, axes @ y.position_m
            centre = (u + v + smooth(v - u)) / 2

            def score(extent):
                margin = extent.radius_m * (turn / 2 + a.rollout_config.heading_error_bound_rad)
                values = []
                for h in (x.heading_rad, y.heading_rad):
                    f = axes @ np.array([np.cos(h), np.sin(h)])
                    side = axes @ np.array([-np.sin(h), np.cos(h)])
                    support = (
                        (extent.fore_m - extent.aft_m) * f
                        + (extent.fore_m + extent.aft_m) * smooth(f)
                        + (extent.port_m - extent.starboard_m) * side
                        + (extent.port_m + extent.starboard_m) * smooth(side)
                    ) / 2
                    values.append(centre + support + margin - bound)
                return np.stack(values, axis=1)

            scores = score(shape)
            by_speed = score(sized)
            sized_fixed.append(by_speed[-2])
            sized_scan.append(by_speed[by_speed.max(axis=1).argmin()])
            residuals.append(scores[scores.max(axis=1).argmin()])
    return dict(
        segment_scan_replay=summarize(residuals, reserve),
        sized_original_replay=summarize(sized_fixed, reserve),
        sized_scan_replay=summarize(sized_scan, reserve),
    )
