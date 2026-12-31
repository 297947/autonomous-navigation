"""Offline diagnostics for the speed-sized preview. No executable output."""

from dataclasses import replace
from math import isfinite

import casadi as ca
import numpy as np

from shipnav.local_planner import feasibility as diag
from shipnav.local_planner import nmpc_traffic as nt


def stress(args, kw, result, extra):
    """Increase the own position error bound in both independent checks."""
    if not isfinite(extra) or extra < 0:
        raise ValueError("invalid extra uncertainty")
    a, _, paths, assessment, _, reserve = args
    points = result[0]
    cfg = a.rollout_config
    inflated = replace(cfg, position_error_bound_m=cfg.position_error_bound_m + extra)
    changed = replace(a, rollout_config=inflated)
    strip = kw["channel"]
    bank = replace(strip, position_error_m=strip.position_error_m + extra)
    row = dict(extra_m=extra, bank_m=min(bank.margin(p.state) for p in points), reserve_m=reserve)
    try:
        gap = min(nt.verify(changed, points, assessment, paths))
        row.update(
            gap_m=gap, surplus_m=gap - reserve, passed=bool(gap >= reserve and row["bank_m"] >= 0)
        )
    except (ValueError, ArithmeticError) as exc:
        row.update(passed=False, reason=str(exc))
    return row


def probe(args, kw, horizon):
    """Minimize one common plane slack with unchanged full-preview reserve."""
    a, guide, paths, assessment, response, reserve = args
    if (
        type(horizon) is not int
        or not 12 <= horizon <= 100
        or len(guide) != 101
        or len(paths) != 4
        or kw.get("speed_padding_mps") is None
        or kw.get("extra_axes")
        or a.rollout_config.step_s != 1
        or assessment.encounter != diag.EncounterType.OVERTAKING
    ):
        raise ValueError("expected segment-speed overtaking preview")
    prefix = guide[: horizon + 1]
    strip = kw["channel"]
    row = dict(
        horizon_s=horizon,
        block_s=kw["tail_block"],
        reserve_m=reserve,
        status="diagnostic_only",
        lp_lower_m=diag.geometric_bound(a, prefix, paths, strip, reserve, segment_speed=True),
    )
    problem = nt._build_problem(
        a,
        prefix,
        paths,
        assessment,
        response,
        reserve,
        channel=strip,
        tail_block=kw["tail_block"],
        center_guess=True,
        speed_padding_mps=kw["speed_padding_mps"],
        diagnostic=True,
    )
    try:
        sol = problem.opti.solve()
        residual = np.asarray(sol.value(ca.vertcat(*problem.excess))).reshape(horizon, 4, 2)
        slack = float(sol.value(problem.slack))
        if (
            not sol.stats()["success"]
            or not np.isfinite(residual).all()
            or not isfinite(slack)
            or slack < -1e-5
            or residual.max() > slack + 1e-5
        ):
            raise ValueError("invalid phase I result")
        i, j, _ = np.unravel_index(residual.argmax(), residual.shape)
        row.update(
            slack_m=slack,
            iterations=sol.stats()["iter_count"],
            peak_start_s=a.now_s + int(i),
            branch=diag.BRANCHES[j],
            peak_m=float(residual.max()),
        )
    except (RuntimeError, ValueError, ArithmeticError) as exc:
        row["reason"] = str(exc).splitlines()[-1]
    return row


def shifted(earlier, now):
    """Use a previous verified preview only as an initializer at the current fix."""
    args, _, result = earlier
    delta = now - args[0].now_s
    commands = result[2]
    if len(commands) != 100 or not 0 < delta < 100 or int(delta) != delta:
        raise ValueError("invalid shift")
    n = int(delta)
    return tuple(commands[n:]) + (commands[-1],) * n


def multistart(args, kw, earlier, mode):
    a, guide, paths, assessment, response, reserve = args
    if mode not in ("alternate", "shifted"):
        raise ValueError("unknown start mode")
    row = dict(mode=mode, block_s=kw["tail_block"], reserve_m=reserve, verified=False)
    warm = shifted(earlier, a.now_s) if mode == "shifted" else None
    center = mode == "alternate" and not kw["center_guess"]
    row["centered"] = center
    try:
        points, it, _ = nt._solve(*args, **(kw | dict(center_guess=center, warm_commands=warm)))
        gap = min(nt.verify(a, points, assessment, paths))
        bank = min(kw["channel"].margin(p.state) for p in points)
        row.update(
            bank_m=bank, gap_m=gap, iterations=it, verified=bool(bank >= 0 and gap >= reserve)
        )
    except (RuntimeError, ValueError, ArithmeticError) as exc:
        row["reason"] = str(exc).splitlines()[-1]
    return row
