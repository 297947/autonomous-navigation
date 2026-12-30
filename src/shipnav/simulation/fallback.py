"""P6.7 single-contact, one-step simulator protection. No cached dispatch."""

from dataclasses import dataclass
from math import dist, isfinite
from time import monotonic

from shipnav.local_planner import trajectory_planner as tp
from shipnav.local_planner.nmpc_traffic import verify
from shipnav.ship_model.servo_mmg import numeric_step
from shipnav.simulation.following import follow
from shipnav.simulation.hybrid_traffic import checked_margin, match_screen
from shipnav.simulation.rolling_traffic import pair

ERRORS = (ValueError, RuntimeError, ArithmeticError, TimeoutError)


@dataclass(frozen=True)
class Protection:
    primary_timeout_s: float
    velocity_jump_mps: float

    def __post_init__(self):
        if not all(isfinite(x) and x > 0 for x in (self.primary_timeout_s, self.velocity_jump_mps)):
            raise ValueError("positive finite simulation thresholds required")


def observation_fault(ctrl, contacts, complete):
    if not complete or len(contacts) != 1:
        return "missing_or_invalid_observation"
    obs = contacts[0].observation
    if obs.ground_velocity_mps is None or not all(map(isfinite, obs.ground_velocity_mps)):
        return "missing_or_invalid_observation"
    old = ctrl.last_observation
    if old is not None:
        if old.vessel_id != obs.vessel_id or obs.observed_at_s - old.observed_at_s != 1:
            return "observation_discontinuity"
        if (
            dist(obs.ground_velocity_mps, old.ground_velocity_mps)
            >= ctrl.protection.velocity_jump_mps
        ):
            return "target_velocity_jump"
    ctrl.last_observation = obs
    return None


def reason(exc):
    msg = str(exc).lower()
    if isinstance(exc, TimeoutError) or any(
        s in msg for s in ("walltime", "cputime", "time_exceeded")
    ):
        return "timeout"
    if isinstance(exc, ArithmeticError) or any(
        s in msg for s in ("nonfinite", "invalid_number", "nan", "invalid ipopt")
    ):
        return "numerical_failure"
    if "infeasible" in msg:
        return "infeasible"
    if "maximum_iterations" in msg:
        return "iteration_limit"
    if "traffic veto" in msg or "reserve" in msg:
        return "traffic_veto"
    if "channel" in msg or "bank" in msg:
        return "bank_veto"
    if any(s in msg for s in ("motion", "actuator", "servo", "limit", "replay", "rudder", "shaft")):
        return "physical_veto"
    return "solver_failure" if isinstance(exc, RuntimeError) else "validation_veto"


def replay_guide(ctrl, a, guide):
    """Treat P5 samples as desired setpoints, then propagate actual lag and rate limits."""
    points = [guide[0]]
    commands = []
    for p in guide[1:]:
        prev = points[-1]
        state, actual = numeric_step(
            ctrl.solver.model,
            prev.state,
            pair(prev.actuators),
            pair(p.actuators),
            ctrl.response,
            a.limits,
        )
        points.append(tp.RolloutPoint(p.time_s, state, tp._ground(state), tp.Actuators(*actual)))
        commands.append(p.actuators)
    return tuple(points), tuple(commands)


def minimum_gap(gaps):
    if len(gaps) != 4 or not all(isfinite(g) and g >= 0 for g in gaps):
        raise ValueError("missing or nonfinite traffic evidence")
    return min(gaps)


def select(ctrl, a, plan, paths, row, *, method="protected", cv_key=None):
    (assessment,) = plan.encounters.assessments
    eligible = {
        c.intent.candidate_id: c for c in plan.candidates if c.status == tp.CandidateStatus.ELIGIBLE
    }
    seed = eligible.get(plan.preferred_candidate_id)
    row.update(mode="review", recovering=ctrl.degraded)
    if seed is None:
        raise ValueError("missing eligible guide")
    floor = minimum_gap(verify(a, seed.rollout, assessment, paths))
    row["preferred_m"] = floor

    def accept(mode, candidate, points, commands, reserve):
        if not commands:
            raise ValueError("missing servo command")
        gap = minimum_gap(verify(a, points, assessment, paths))
        if gap < reserve:
            raise ValueError("reserve veto")
        bank = checked_margin(ctrl, a, points, ctrl.hybrid_width_m)
        if not isfinite(bank) or bank < 0:
            raise ValueError("bank veto")
        first = points[1]
        state = ctrl.replay(
            ctrl.solver.model, a.initial, a.current, commands[0], first.actuators, a.limits
        )
        if state != first.state:
            raise ValueError("first action replay discrepancy")
        ctrl.degraded = mode in ("follow", "p5")
        row.update(
            mode=mode,
            bank_m=bank,
            reserve_m=reserve,
            min_gap_m=gap,
            guide=candidate.intent.candidate_id if candidate else None,
        )
        return candidate, points, commands[:1]

    def reject(key, exc):
        row["rejected"].append(
            dict(
                source=key,
                reason=reason(exc),
                detail=str(exc).splitlines()[-1] if str(exc) else type(exc).__name__,
            )
        )

    # Benchmark arms restrict candidate selection only. All use the same gates.
    if method in ("route", "p5_cv", "p5_multi"):
        key = cv_key if method == "p5_cv" else plan.preferred_candidate_id
        if method == "route":
            key = next(
                (
                    c.intent.candidate_id
                    for c in plan.candidates
                    if not c.intent.hold_current
                    and c.intent.heading_offset_rad == 0
                    and c.intent.shaft_factor == 1
                ),
                None,
            )
        try:
            if key not in plan.ranked_candidate_ids or key not in eligible:
                raise ValueError("requested candidate not independently eligible")
            candidate = eligible[key]
            reserve = max(floor, minimum_gap(verify(a, candidate.rollout, assessment, paths)))
            points, commands = replay_guide(ctrl, a, candidate.rollout)
            return accept(method, candidate, points, commands, reserve)
        except ERRORS as exc:
            reject(method, exc)
            raise
    if method not in ("nmpc", "protected"):
        raise ValueError("unknown comparison method")

    started = monotonic()
    try:
        points, commands = ctrl.propose(a, seed.rollout)
        if monotonic() - started >= ctrl.protection.primary_timeout_s:
            raise TimeoutError("late primary preview")
        return accept("nmpc", seed, points, commands, floor)
    except ERRORS as exc:
        reject("nmpc", exc)
        ctrl.previous_preview = None
        ctrl.solver.commands = ()
        ctrl.solver._guess = None
        if method == "nmpc":
            raise

    # Abandon the pass when straight following is independently supported.
    try:
        trial = {}
        match_screen(a, ctrl.solver.model, ctrl.response, paths[0], trial)
        _, points, commands = follow(a, ctrl.solver.model, ctrl.response, plan, paths, trial)
        return accept("follow", None, points, commands, floor)
    except ERRORS as exc:
        reject("follow", exc)
    for key in plan.ranked_candidate_ids:
        candidate = eligible.get(key)
        if candidate is None:
            continue
        try:
            reserve = max(floor, minimum_gap(verify(a, candidate.rollout, assessment, paths)))
            points, commands = replay_guide(ctrl, a, candidate.rollout)
            return accept("p5", candidate, points, commands, reserve)
        except ERRORS as exc:
            reject(key, exc)
    raise ValueError("no independently verified fallback")
