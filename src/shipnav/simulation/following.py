"""Conservative straight-leg following trial. No overtaking or duty release."""

from math import cos, sin

import numpy as np

from shipnav.local_planner import trajectory_planner as tp
from shipnav.local_planner.colregs import EncounterType, Responsibility
from shipnav.local_planner.nmpc_traffic import verify
from shipnav.ship_model.servo_mmg import numeric_step


def forecast(a, model, response, shaft):
    """Propagate actual actuator lag throughout the P5 grid."""
    x = a.initial
    c = a.current
    points = [tp.RolloutPoint(a.now_s, x, tp._ground(x), c)]
    cmd = tp.Actuators(0.0, shaft)
    for t in a.rollout_config.offsets_s[1:]:
        x, actual = numeric_step(
            model, x, [c.rudder_rad, c.shaft_rps], [0.0, shaft], response, a.limits
        )
        c = tp.Actuators(*actual)
        points.append(tp.RolloutPoint(a.now_s + t, x, tp._ground(x), c))
    return tuple(points), (cmd,) * (len(points) - 1)


def terminal_speed_plan(a, model, response, target_speed):
    """Find a constant shaft setpoint matching terminal surge in a bracket."""
    lo, hi = a.limits.shaft_min_rps, a.current.shaft_rps
    best = forecast(a, model, response, lo)
    if best[0][-1].state.surge_mps > target_speed:
        return best, "minimum_shaft"
    high = forecast(a, model, response, hi)
    if high[0][-1].state.surge_mps <= target_speed:
        return high, "hold"
    for _ in range(12):
        mid = (lo + hi) / 2
        trial = forecast(a, model, response, mid)
        if trial[0][-1].state.surge_mps <= target_speed:
            lo, best = mid, trial
        else:
            hi = mid
    return best, "bracketed"


def follow(a, model, response, plan, paths, row):
    (assessment,) = plan.encounters.assessments
    if (
        assessment.encounter != EncounterType.OVERTAKING
        or assessment.own_responsibility != Responsibility.GIVE_WAY
        or not response.saturated
        or len(a.route.points_m) != 2
    ):
        raise ValueError("unsupported following case")
    start, end = np.array(a.route.points_m)
    axis = (end - start) / np.linalg.norm(end - start)
    own = a.initial
    if (
        np.linalg.norm(axis - [cos(own.heading_rad), sin(own.heading_rad)]) > 1e-7
        or max(abs(own.sway_mps), abs(own.yaw_rate_radps), abs(a.current.rudder_rad)) > 1e-7
    ):
        raise ValueError("requires straight steady heading")
    lead = paths[0].states[0]
    speed = float(axis @ lead.ground_velocity_mps)
    if speed <= 0 or np.linalg.norm(lead.ground_velocity_mps - speed * axis) > 0.01:
        raise ValueError("leader not parallel")
    (points, commands), mode = terminal_speed_plan(a, model, response, speed)
    row.update(
        mode=mode,
        target_mps=speed,
        surge_mps=own.surge_mps,
        terminal_mps=points[-1].state.surge_mps,
        shaft_rps=commands[0].shaft_rps,
    )
    clearance = min(
        float(axis @ (np.asarray(s.position_m) - [p.state.x_m, p.state.y_m]))
        for path in paths
        for s, p in zip(path.states, points, strict=True)
    )
    row["minimum_lead_m"] = clearance
    if clearance <= 0:
        raise ValueError("predicted pass in follow-only mode")
    gaps = verify(a, points, assessment, paths)
    # Compare to the top ranked guide. Never shop for a lower reserve.
    seed = next(c for c in plan.candidates if c.intent.candidate_id == plan.preferred_candidate_id)
    reserve = min(verify(a, seed.rollout, assessment, paths))
    row.update(reserve_m=reserve, min_gap_m=min(gaps))
    if min(gaps) < reserve:
        raise ValueError("below preferred P5 reserve")
    row.update(guide=seed.intent.candidate_id)
    # The guide is only a reserve reference, never the executed P5 candidate.
    return None, points, commands
