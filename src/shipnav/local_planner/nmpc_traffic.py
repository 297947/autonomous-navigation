"""Offline single-contact refinement of a robust P5 candidate. No dispatch."""

from math import atan2, cos, hypot, pi, sin
from types import SimpleNamespace

import casadi as ca
import numpy as np

from shipnav.local_planner import trajectory_planner as tp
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


def plane(own, target, i, shape, config):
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

    angle = max(angles, key=score)
    axis = np.array([cos(angle), sin(angle)])
    bound = min(axis @ b.position_m, axis @ c.position_m) - peer.support_m(tuple(-axis))
    return axis, bound - guide.padding_m - config.separation_tolerance_m


def optimize(a, guide, paths, assessment, response, reserve):
    """Direct multiple shooting. States include both actual actuator values."""
    model = create_dynamics_model(a.profile)
    graph = build_symbolic_mmg(model, rudder_blend_rad=RUDDER_BLEND_RAD)
    lim = a.limits
    step = servo_graph(graph, graph.parameters(model), response, lim)
    shape = a.domain.extents(lim.ground_speed_max_mps, condition_id=a.condition_id)
    own = path_for(a, guide)
    count = len(guide) - 1
    o = ca.Opti()
    z = o.variable(8, count + 1)
    cmd = o.variable(2, count)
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
    o.set_initial(z, initial)
    o.set_initial(cmd, initial[6:, 1:])
    o.subject_to(z[:, 0] == initial[:, 0])
    o.subject_to(o.bounded(-lim.rudder_max_rad, cmd[0, :], lim.rudder_max_rad))
    o.subject_to(o.bounded(lim.shaft_min_rps, cmd[1, :], lim.shaft_max_rps))
    peak = response.peak_change(lim)
    nominal = a.profile.nominal_shaft_rate_rps
    start, end = a.route.points_m
    theta = atan2(end[1] - start[1], end[0] - start[0])
    cost = 0

    def smooth(t):
        return ca.sqrt(t * t + 1e-6)

    for i in range(count):
        x, y = z[:, i], z[:, i + 1]
        diff = cmd[:, i] - x[6:]
        o.subject_to(o.bounded(-peak, diff, peak))
        xf, actual, g = step(x[:6], x[6:], cmd[:, i])
        o.subject_to(y == ca.vertcat(xf, actual))
        o.subject_to(g >= 0)
        o.subject_to(ca.sumsqr(y[:2] - x[:2]) <= lim.ground_speed_max_mps**2)
        turn = smooth(y[2] - x[2])
        o.subject_to(turn <= a.screen_config.max_heading_change_rad)
        margin = shape.radius_m * (turn / 2 + a.rollout_config.heading_error_bound_rad)
        for path in paths:
            axis, bound = plane(own, path, i, shape, a.screen_config)
            # Both endpoints must clear the worst support at either heading.
            centre = ca.dot(axis, (x[:2] + y[:2]) / 2) + smooth(ca.dot(axis, y[:2] - x[:2])) / 2
            for psi in (x[2], y[2]):
                f = axis[0] * ca.cos(psi) + axis[1] * ca.sin(psi)
                lateral = axis[1] * ca.cos(psi) - axis[0] * ca.sin(psi)
                support = (
                    (shape.fore_m - shape.aft_m) * f
                    + (shape.fore_m + shape.aft_m) * smooth(f)
                    + (shape.port_m - shape.starboard_m) * lateral
                    + (shape.port_m + shape.starboard_m) * smooth(lateral)
                ) / 2
                o.subject_to(centre + support + margin <= bound - 0.1 - reserve)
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
    o.minimize(cost)
    o.solver(
        "ipopt",
        {"print_time": False},
        {"print_level": 0, "sb": "yes", "max_iter": 100, "tol": 1e-8, "bound_relax_factor": 0.0},
    )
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
    return tuple(points), solution.stats()["iter_count"]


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
