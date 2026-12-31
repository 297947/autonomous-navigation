"""Offline speed matching or lateral servo tracking in a straight strip."""

from collections import deque
from dataclasses import replace

import numpy as np

from shipnav.local_planner.adaptive_preview import PreviousPreview, schedule
from shipnav.local_planner.colregs import EncounterType, Responsibility
from shipnav.local_planner.nmpc_traffic import channel_preview, verify
from shipnav.ship_model.servo_mmg import numeric_step
from shipnav.simulation.following import follow


def geometry(a):
    if len(a.route.points_m) != 2:
        raise ValueError("requires one straight leg")
    start, end = np.asarray(a.route.points_m)
    length = np.linalg.norm(end - start)
    if not np.isfinite(length) or length <= 0:
        raise ValueError("invalid route axis")
    return start, (end - start) / length


def bank_margin(a, points, width):
    start, axis = geometry(a)
    normal = np.array([-axis[1], axis[0]])
    peak = max(abs(normal @ ([p.state.x_m, p.state.y_m] - start)) for p in points)
    # One-second grid. Allow half a step of motion to the nearest sample.
    buffer = (
        a.domain.hull.bounding_radius_m
        + a.rollout_config.position_error_bound_m
        + 0.5 * a.limits.ground_speed_max_mps * a.rollout_config.step_s
    )
    return float(width / 2 - buffer - peak)


def match_screen(a, model, response, path, row):
    """Necessary longitudinal room under continued observed velocity only."""
    _, axis = geometry(a)
    lead = path.states[0]
    speed = float(axis @ lead.ground_velocity_mps)
    x = a.initial
    if path.hull is None or speed <= 0:
        raise ValueError("invalid leader")
    room = float(
        axis @ (np.asarray(lead.position_m) - [x.x_m, x.y_m])
        - a.domain.hull.bounding_radius_m
        - path.hull.bounding_radius_m
    )
    n = a.limits.shaft_min_rps
    row["room_m"] = room
    if model._derivative((0, 0, 0, speed, 0, 0), 0, n)[3] >= 0 and x.surge_mps > speed:
        raise ValueError("minimum shaft sustains closing")
    actual = [a.current.rudder_rad, a.current.shaft_rps]
    for t in range(1, 601):
        x, actual = numeric_step(model, x, actual, [0.0, n], response, a.limits)
        closure = float(axis @ ([x.x_m - a.initial.x_m, x.y_m - a.initial.y_m]) - speed * t)
        row.update(screen_s=t, closure_m=closure)
        if closure >= room:
            raise ValueError("insufficient room before speed match")
        if x.surge_mps <= speed:
            return
    raise ValueError("speed match beyond diagnostic horizon")


def checked_margin(ctrl, a, points, width):
    margin = bank_margin(a, points, width)
    if ctrl.channel:
        oriented = min(ctrl.channel.margin(p.state) for p in points)
        return min(margin, oriented) if np.isfinite(oriented) else -np.inf
    return margin


def select(ctrl, a, plan, paths, row, *, prefix=10):
    (assessment,) = plan.encounters.assessments
    if (
        assessment.encounter != EncounterType.OVERTAKING
        or assessment.own_responsibility != Responsibility.GIVE_WAY
    ):
        raise ValueError("requires active overtaking duty")
    width = ctrl.hybrid_width_m
    if not ctrl.lateral_started:
        trial = {}
        row["following"] = trial
        try:
            match_screen(a, ctrl.solver.model, ctrl.response, paths[0], trial)
            result = follow(a, ctrl.solver.model, ctrl.response, plan, paths, trial)
            margin = checked_margin(ctrl, a, result[1], width)
            if not margin >= 0:
                raise ValueError("bank veto")
            row.update(
                mode="follow",
                bank_m=margin,
                min_gap_m=trial["min_gap_m"],
                reserve_m=trial["reserve_m"],
            )
            return result
        except ValueError as exc:
            trial["veto"] = str(exc)
    candidates = {c.intent.candidate_id: c for c in plan.candidates}
    preferred = candidates[plan.preferred_candidate_id]
    floor = min(verify(a, preferred.rollout, assessment, paths))
    row["preferred_m"] = floor
    options = deque((key, 1.0) for key in plan.ranked_candidate_ids)
    retries_left = 3
    while options:
        key, factor = options.popleft()
        guide = candidates[key]
        if not ctrl.lateral_started and not guide.intent.heading_offset_rad:
            continue
        try:
            reference = guide.rollout
            if factor < 1:
                reference = (reference[0],) + tuple(
                    replace(
                        p,
                        actuators=replace(
                            p.actuators,
                            shaft_rps=max(a.limits.shaft_min_rps, p.actuators.shaft_rps * factor),
                        ),
                    )
                    for p in reference[1:]
                )
            points, commands = ctrl.propose(a, reference)
            margin = checked_margin(ctrl, a, points, width)
            # Exhaust nominal options before retrying near-boundary guides.
            if factor == 1 and margin >= -10 and retries_left:
                retries_left -= 1
                options.extend((key, f) for f in (0.95, 0.85))
            if not margin >= 0:
                raise ValueError("bank veto")
            gap = min(verify(a, points, assessment, paths))
            reserve = max(floor, min(verify(a, guide.rollout, assessment, paths)))
            if not gap >= reserve:
                raise ValueError("reserve veto")
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            row["rejected"].append(
                [key if factor == 1 else f"{key}@{factor}", str(exc).splitlines()[-1]]
            )
            continue
        ctrl.lateral_started = True
        row.update(
            mode="lateral",
            shaft_scale=factor,
            guide=key,
            min_gap_m=gap,
            reserve_m=reserve,
            bank_m=margin,
        )
        return guide, points, commands
    # Full-horizon fallback after the short tracker exhausts its guides.
    if ctrl.channel and ctrl.long_preview:
        key = next(
            (
                k
                for k in plan.ranked_candidate_ids
                if ctrl.lateral_started or candidates[k].intent.heading_offset_rad
            ),
            None,
        )
        if key is not None:
            guide = candidates[key]
            previous = ctrl.previous_preview
            ctrl.previous_preview = None
            warm = previous is not None and previous.matches(a, assessment.target_id)
            blocks = (
                schedule(floor, a.domain.hull.bounding_radius_m, warm)
                if ctrl.adaptive_preview
                else (8,)
            )
            for index, block in enumerate(blocks):
                use_warm = warm and index == 0
                if ctrl.adaptive_preview:
                    attempt = dict(block_s=block, warm=use_warm)
                    row.setdefault("attempts", []).append(attempt)
                try:
                    points, commands, metrics = channel_preview(
                        a,
                        guide.rollout,
                        paths,
                        assessment,
                        ctrl.response,
                        ctrl.channel,
                        floor=floor,
                        tail_block=block,
                        center_guess=ctrl.adaptive_preview
                        and not use_warm
                        and (index > 0 or block < 8),
                        warm_commands=previous.shifted if use_warm else None,
                    )
                    margin = checked_margin(ctrl, a, points, width)
                    if not margin >= 0:
                        raise ValueError("bank veto")
                except (ValueError, RuntimeError, ArithmeticError) as exc:
                    reason = str(exc).splitlines()[-1]
                    row["rejected"].append([key + "@100s", reason])
                    if ctrl.adaptive_preview:
                        attempt["reason"] = reason
                    continue
                ctrl.lateral_started = True
                if ctrl.adaptive_preview:
                    ctrl.previous_preview = PreviousPreview.after(
                        assessment.target_id, points, commands, prefix
                    )
                    attempt["iterations"] = metrics["iterations"]
                row.update(metrics, mode="long_preview", guide=key)
                return guide, points, commands
    # A failed long-range speed match does not forbid a verified temporary prefix.
    if ctrl.channel and not ctrl.lateral_started and "mode" not in trial:
        temporary = {}
        row["temporary"] = temporary
        try:
            result = follow(a, ctrl.solver.model, ctrl.response, plan, paths, temporary)
            margin = checked_margin(ctrl, a, result[1], width)
            if not margin >= 0:
                raise ValueError("bank veto")
        except ValueError as exc:
            temporary["veto"] = str(exc)
        else:
            row.update(
                mode="temporary",
                bank_m=margin,
                min_gap_m=temporary["min_gap_m"],
                reserve_m=temporary["reserve_m"],
            )
            return result
    raise ValueError("no verified lateral preview")
