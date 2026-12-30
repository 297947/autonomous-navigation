"""Offline single-contact refinement of a robust P5 candidate. No dispatch."""

from dataclasses import replace
from math import atan2, cos, hypot, pi, sin
from types import SimpleNamespace

import casadi as ca
import numpy as np

from shipnav.local_planner import trajectory_planner as tp
from shipnav.local_planner.adaptive_preview import shooting_guess
from shipnav.local_planner.channel import Channel
from shipnav.local_planner.colregs import EncounterType
from shipnav.local_planner.dynamic_domain import BodyExtents, _segment_body, screen_dynamic_domains
from shipnav.local_planner.nmpc_tracking import RUDDER_BLEND_RAD
from shipnav.local_planner.noncooperative import alternatives, select_independent
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.ship_model.mmg_symbolic import build_symbolic_mmg
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.ship_model.servo_mmg import numeric_step, servo_graph


def path_for(a, points):
    return tp._vessel_path(points, a.own_id, a.domain, a.rollout_config, a.now_s)


def verify(a, points, assessment, paths):
    """Keep initial responsibility on the observed CV track, screen every branch."""
    motion = tp._validate_rollout(
        points, a.initial, a.current, a.limits, a.rollout_config, a.domain, a.condition_id, a.now_s
    )
    if motion.status != tp.GateStatus.PASS:
        raise ValueError(motion.reason)
    own = path_for(a, points)
    static = tp._static_gate(own, a.domain, a.water, a.condition_id, a.screen_config)
    if static.status != tp.GateStatus.PASS:
        raise ValueError(static.reason)
    if len(paths) != 4 or any(p.vessel_id != assessment.target_id for p in paths):
        raise ValueError("missing or mismatched scenarios")
    rule = tp._rule_gate(assessment, points, paths[0], a.rule_config).result
    if rule.status != tp.GateStatus.PASS:
        raise ValueError(rule.reason)
    gaps = []
    for path in paths:
        (screen,) = screen_dynamic_domains(
            own=own,
            targets=(path,),
            domain=a.domain,
            condition_id=a.condition_id,
            now_s=a.now_s,
            config=a.screen_config,
        )
        if screen.status != ScreenStatus.NO_NOMINAL_CONFLICT:
            raise ValueError("traffic veto: " + screen.status.value)
        gaps.append(screen.expanded_own_domain.minimum_axis_gap_bound_m)
    return gaps


def plane(own, target, i, shape, config, *, direction=None):
    """Pick a fixed separating direction from guide and target body axes."""
    u, v = own.states[i : i + 2]
    b, c = target.states[i : i + 2]
    peer = _segment_body(b, c, BodyExtents.hull(target.hull), target.hull, config, expanded=True)
    guide = _segment_body(u, v, shape, own.hull, config, expanded=True)
    if peer is None or guide is None:
        raise ValueError("unknown uncertainty")
    dx, dy = np.subtract(b.position_m, u.position_m)
    angles = [atan2(dy, dx)]
    for st in (u, b):
        if st.heading_rad is not None:
            angles.extend(st.heading_rad + k * pi / 2 for k in range(4))

    def score(theta):
        axis = (cos(theta), sin(theta))
        return (
            dx * axis[0]
            + dy * axis[1]
            - guide.support_m(axis)
            - peer.support_m((-axis[0], -axis[1]))
        )

    if direction is None:
        angle = max(angles, key=score)
        axis = np.array([cos(angle), sin(angle)])
    else:
        axis = np.asarray(direction, dtype=float)
        if axis.shape != (2,) or not abs(hypot(*axis) - 1) < 1e-10:
            raise ValueError("expected unit direction")
    bound = min(axis @ b.position_m, axis @ c.position_m) - peer.support_m(tuple(-axis))
    return axis, bound - guide.padding_m - config.separation_tolerance_m


def move_indices(count, tail_block):
    """One-second holds through the near field, then shared setpoints."""
    if type(tail_block) is not int or tail_block < 1 or count < 1:
        raise ValueError("invalid control grid")
    return [i if i < 12 else 12 + (i - 12) // tail_block for i in range(count)]


def optimize(a, guide, paths, assessment, response, reserve):
    points, iterations, _ = _solve(a, guide, paths, assessment, response, reserve)
    return points, iterations


def _ground_vector(x):
    c, s = ca.cos(x[2]), ca.sin(x[2])
    return ca.vertcat(c * x[3] - s * x[4], s * x[3] + c * x[4])


def _velocity_controls(v0, v1, chord):
    """Quadratic Bezier derivative of a cubic Hermite position interpolant."""
    return v0, 3 * chord - v0 - v1, v1


def _speed_shape(domain, condition, speed):
    base = domain.extents(0.0, condition_id=condition)
    fore = (
        base.fore_m
        + domain.policy.response_time_s * speed
        + speed**2 / (2 * domain.manoeuvre.scenario_braking_deceleration_mps2)
    )
    # Smooth upper maximum also covers profiles with the longer aft extent.
    longitudinal = (fore + base.aft_m + ca.sqrt((fore - base.aft_m) ** 2 + 1e-8)) / 2
    return SimpleNamespace(
        fore_m=fore,
        aft_m=base.aft_m,
        port_m=base.port_m,
        starboard_m=base.starboard_m,
        radius_m=ca.sqrt(longitudinal**2 + max(base.port_m, base.starboard_m) ** 2),
    )


def _audit_speeds(points, bounds, padding, limit):
    """Reject even a successful NLP if numeric replay exceeds its sizing budget."""
    if len(bounds) != len(points) - 1:
        raise ValueError("missing segment bounds")
    for x, y, bound in zip(points[:-1], points[1:], bounds, strict=True):
        a, b = x.state, y.state
        controls = _velocity_controls(
            np.array(tp._ground(a)),
            np.array(tp._ground(b)),
            np.array([b.x_m - a.x_m, b.y_m - a.y_m]),
        )
        if not (
            padding <= bound <= limit
            and all(np.linalg.norm(v) + padding <= bound for v in controls)
        ):
            raise ValueError("segment speed replay veto")


def _build_problem(
    a,
    guide,
    paths,
    assessment,
    response,
    reserve,
    *,
    channel=None,
    tail_block=1,
    center_guess=False,
    warm_commands=None,
    speed_padding_mps=None,
    extra_axes=None,
    diagnostic=False,
):
    """Direct multiple shooting. States include both actual actuator values."""
    model = create_dynamics_model(a.profile)
    graph = build_symbolic_mmg(model, rudder_blend_rad=RUDDER_BLEND_RAD)
    lim = a.limits
    # The peak-change constraints keep every hold in the exponential regime.
    # Avoid differentiating the saturation switch. Numeric replay uses the original servo.
    smooth_response = replace(response, saturated=False) if channel else response
    step = servo_graph(graph, graph.parameters(model), smooth_response, lim)
    shape = a.domain.extents(lim.ground_speed_max_mps, condition_id=a.condition_id)
    own = path_for(a, guide)
    count = len(guide) - 1
    o = ca.Opti()
    z = o.variable(8, count + 1)
    speeds = None
    if speed_padding_mps is not None:
        if (
            not channel
            or a.rollout_config.step_s != 1
            or diagnostic
            or not 0 <= speed_padding_mps < lim.ground_speed_max_mps - 0.005
        ):
            raise ValueError("invalid segment speed configuration")
        speeds = o.variable(count)
        o.set_initial(speeds, lim.ground_speed_max_mps)
        # Leave 5 mm/s of room for symbolic versus numeric replay discrepancies.
        offset = speed_padding_mps + 0.005
        o.subject_to(o.bounded(offset, speeds, lim.ground_speed_max_mps))
    excess = []
    slack = 0
    if diagnostic:
        slack = o.variable()
        o.subject_to(slack >= 0)
        o.set_initial(slack, 10.0)
    indices = move_indices(count, tail_block)
    moves = o.variable(2, indices[-1] + 1)
    cmd = moves[:, indices]
    initial = np.array(
        [
            [
                p.state.x_m,
                p.state.y_m,
                p.state.heading_rad,
                p.state.surge_mps,
                p.state.sway_mps,
                p.state.yaw_rate_radps,
                p.actuators.rudder_rad,
                p.actuators.shaft_rps,
            ]
            for p in guide
        ]
    ).T
    initial[2] = np.unwrap(initial[2])
    starts = [i for i, b in enumerate(indices) if not i or b != indices[i - 1]]
    move_guess = initial[6:, np.array(starts) + 1]
    if warm_commands is not None:
        guess, move_guess = shooting_guess(a, model, response, warm_commands, indices)
        o.set_initial(z, guess)
    elif channel and center_guess:
        # Shrink cross-track deviations of the starting guess only.
        # Keep guide costs, dynamics constraints and actual initial state unchanged.
        guess = initial.copy()
        normal = np.array([-sin(channel.heading), cos(channel.heading)])
        cross = channel.cross(initial[0], initial[1])
        peak = max(abs(cross))
        if peak > channel.disk_limit:
            guess[:2, 1:] -= np.outer(normal, cross[1:] - cross[0]) * (
                1 - 0.9 * channel.disk_limit / peak
            )
        o.set_initial(z, guess)
    else:
        o.set_initial(z, initial)
    o.set_initial(moves, move_guess)
    o.subject_to(z[:, 0] == initial[:, 0])
    o.subject_to(o.bounded(-lim.rudder_max_rad, moves[0, :], lim.rudder_max_rad))
    o.subject_to(o.bounded(lim.shaft_min_rps, moves[1, :], lim.shaft_max_rps))
    peak = response.peak_change(lim)
    nominal = a.profile.nominal_shaft_rate_rps
    start, end = a.route.points_m
    theta = atan2(end[1] - start[1], end[0] - start[0])
    cost = 0

    def smooth(t):
        return ca.sqrt(t * t + 1e-6)

    for i in range(count):
        x, y = z[:, i], z[:, i + 1]
        if channel:
            channel.constrain(o, y, ca)
        diff = cmd[:, i] - x[6:]
        o.subject_to(o.bounded(-peak, diff, peak))
        xf, actual, g = step(x[:6], x[6:], cmd[:, i])
        o.subject_to(y == ca.vertcat(xf, actual))
        o.subject_to(g >= 0)
        o.subject_to(ca.sumsqr(y[:2] - x[:2]) <= lim.ground_speed_max_mps**2)
        turn = smooth(y[2] - x[2])
        o.subject_to(turn <= a.screen_config.max_heading_change_rad)
        segment = shape
        if speeds is not None:
            controls = _velocity_controls(_ground_vector(x), _ground_vector(y), y[:2] - x[:2])
            for v in controls:
                o.subject_to(ca.sumsqr(v) <= (speeds[i] - offset) ** 2)
            segment = _speed_shape(a.domain, a.condition_id, speeds[i])
        margin = segment.radius_m * (turn / 2 + a.rollout_config.heading_error_bound_rad)
        # A replay cut supplements the original direction, never replaces it.
        planes = [plane(own, path, i, shape, a.screen_config) for path in paths]
        if extra_axes:
            for j, path in enumerate(paths):
                if (j, i) in extra_axes:
                    planes.append(
                        plane(own, path, i, shape, a.screen_config, direction=extra_axes[j, i])
                    )
        for axis, bound in planes:
            # Both endpoints must clear the worst support at either heading.
            centre = ca.dot(axis, (x[:2] + y[:2]) / 2) + smooth(ca.dot(axis, y[:2] - x[:2])) / 2
            for psi in (x[2], y[2]):
                f = axis[0] * ca.cos(psi) + axis[1] * ca.sin(psi)
                lateral = axis[1] * ca.cos(psi) - axis[0] * ca.sin(psi)
                support = (
                    (segment.fore_m - segment.aft_m) * f
                    + (segment.fore_m + segment.aft_m) * smooth(f)
                    + (segment.port_m - segment.starboard_m) * lateral
                    + (segment.port_m + segment.starboard_m) * smooth(lateral)
                ) / 2
                required = bound - 0.1 - reserve
                lhs = centre + support + margin
                if diagnostic:
                    excess.append(lhs - required)
                    o.subject_to(lhs - required <= slack)
                else:
                    o.subject_to(lhs <= required)
        cross = (y[1] - start[1]) * cos(theta) - (y[0] - start[0]) * sin(theta)
        cost += (
            (cross / 40) ** 2
            + 4 * (1 - ca.cos(y[2] - theta))
            + 0.8 * (y[3] - a.profile.nominal_speed_mps) ** 2
        )
        cost += 0.5 * ca.sumsqr((y[:2] - initial[:2, i + 1]) / 40)
        cost += 0.4 * y[6] ** 2 + 2 * (y[7] / nominal - 1) ** 2 + 0.05 * ca.sumsqr(diff / peak)
    if assessment.encounter in (EncounterType.HEAD_ON, EncounterType.CROSSING_GIVE_WAY):
        j = int(a.rule_config.action_window_s)
        course = z[2, j] + ca.atan2(z[4, j], z[3, j])
        base = initial[2, 0] + atan2(initial[4, 0], initial[3, 0])
        o.subject_to(course <= base - a.rule_config.min_course_change_rad - 0.002)
    o.minimize(slack + 1e-4 * cost if diagnostic else cost)
    o.solver(
        "ipopt",
        {"print_time": False},
        {
            "print_level": 0,
            "sb": "yes",
            "max_iter": 300 if diagnostic else 100,
            "tol": 1e-6 if diagnostic else 1e-8,
            "bound_relax_factor": 0.0,
        },
    )
    return SimpleNamespace(
        speeds=speeds,
        opti=o,
        states=z,
        commands=cmd,
        model=model,
        initial=initial,
        excess=excess,
        slack=slack,
    )


def _solve(
    a,
    guide,
    paths,
    assessment,
    response,
    reserve,
    *,
    channel=None,
    tail_block=1,
    center_guess=False,
    warm_commands=None,
    speed_padding_mps=None,
    extra_axes=None,
):
    problem = _build_problem(
        a,
        guide,
        paths,
        assessment,
        response,
        reserve,
        channel=channel,
        tail_block=tail_block,
        center_guess=center_guess,
        warm_commands=warm_commands,
        speed_padding_mps=speed_padding_mps,
        extra_axes=extra_axes,
    )
    o, cmd, model, initial = problem.opti, problem.commands, problem.model, problem.initial
    lim = a.limits
    solution = o.solve()
    commands = solution.value(cmd).T
    if not solution.stats()["success"] or not np.isfinite(commands).all():
        raise ValueError("solver failure")
    points = [guide[0]]
    state = a.initial
    actual = initial[6:, 0]
    for i, c in enumerate(commands):
        state, actual = numeric_step(model, state, actual, c, response, lim)
        points.append(
            tp.RolloutPoint(a.now_s + i + 1, state, tp._ground(state), tp.Actuators(*actual))
        )
    if problem.speeds is not None:
        _audit_speeds(
            points,
            np.atleast_1d(solution.value(problem.speeds)),
            speed_padding_mps,
            lim.ground_speed_max_mps,
        )
    return tuple(points), solution.stats()["iter_count"], tuple(tp.Actuators(*c) for c in commands)


def channel_preview(
    a,
    guide,
    paths,
    assessment,
    response,
    channel,
    *,
    tail_block=8,
    floor=0.0,
    center_guess=False,
    warm_commands=None,
    speed_padding_mps=None,
):
    """Verify a fresh P5 seed and independently replay every second."""
    if (
        a.rollout_config.step_s != 1
        or len(guide) != 101
        or len(a.route.points_m) != 2
        or not np.isfinite(floor)
        or floor < 0
    ):
        raise ValueError("requires 100 s straight channel and nonnegative reserve")
    if channel != Channel.from_setup(a, channel.width_m):
        raise ValueError("channel does not match setup")
    if not channel.margin(a.initial) >= 0:
        raise ValueError("initial channel violation")
    reserve = max(floor, min(verify(a, guide, assessment, paths)))
    points, it, commands = _solve(
        a,
        guide,
        paths,
        assessment,
        response,
        reserve,
        channel=channel,
        tail_block=tail_block,
        center_guess=center_guess,
        warm_commands=warm_commands,
        speed_padding_mps=speed_padding_mps,
    )
    gaps = verify(a, points, assessment, paths)
    margin = min(channel.margin(p.state) for p in points)
    if not margin >= 0 or not min(gaps) >= reserve:
        raise ValueError("channel or reserve veto")
    return (
        points,
        commands,
        dict(
            iterations=it,
            bank_m=margin,
            min_gap_m=min(gaps),
            reserve_m=reserve,
            moves=move_indices(100, tail_block)[-1] + 1,
        ),
    )


def refine(setup, contact, assessor, envelope, response):
    a = SimpleNamespace(**setup)
    if a.rollout_config.step_s != 1 or len(a.route.points_m) != 2:
        raise ValueError("requires one-second grid and single straight leg")
    plan = tp.plan_local_trajectories(**setup, contacts=(contact,), assessor=assessor)
    if not a.traffic_snapshot_complete:
        return dict(status="review", reason="incomplete traffic snapshot")
    selected = select_independent(plan, a, (contact,), a.now_s, envelope)
    if selected.status != tp.PlanStatus.RANKED:
        return dict(status="review", reason=selected.reason)
    guide = next(
        c.rollout
        for c in selected.candidates
        if c.intent.candidate_id == selected.preferred_candidate_id
    )
    (assessment,) = plan.encounters.assessments
    paths = (contact.path, *alternatives(contact.path, envelope))
    result = dict(
        status="review", encounter=assessment.encounter, seed=selected.preferred_candidate_id
    )
    hold = next(c for c in plan.candidates if c.intent.hold_current)
    result["hold_first_possible_s"] = (
        hold.traffic[0].expanded_own_domain.first_possible_segment_start_s if hold.traffic else None
    )
    try:
        result["seed_gaps_m"] = verify(a, guide, assessment, paths)
        reserve = min(result["seed_gaps_m"])
        points, it = optimize(a, guide, paths, assessment, response, reserve)
        result["iterations"] = it
        gaps = verify(a, points, assessment, paths)
        if min(gaps) < reserve:
            raise ValueError("worst expanded gap below P5 seed")
    except (RuntimeError, ArithmeticError, ValueError) as exc:
        return result | dict(reason=str(exc))

    def deviation(seq):
        (x, y), (u, v) = a.route.points_m
        return max(
            abs((p.state.y_m - y) * (u - x) - (p.state.x_m - x) * (v - y)) for p in seq
        ) / hypot(u - x, v - y)

    return result | dict(
        status="verified_preview",
        gaps_m=gaps,
        seed_peak_m=deviation(guide),
        peak_m=deviation(points),
        end_xy_m=[points[-1].state.x_m, points[-1].state.y_m],
    )
