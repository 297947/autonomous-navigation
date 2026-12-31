"""P5.13 finite-control-set MPC for two cooperating simulated vessels only."""

from dataclasses import dataclass, replace
from itertools import combinations

from shipnav.local_planner.colregs import Responsibility
from shipnav.local_planner.dynamic_domain import screen_dynamic_domains
from shipnav.local_planner.target_tracking import MotionModel
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.local_planner.trajectory_planner import (
    CLEAR,
    CandidateStatus,
    GateStatus,
    PlanStatus,
    _metrics,
    _vessel_path,
)


@dataclass(frozen=True)
class Contract:
    give_way_id: str
    offers: tuple[str, str]
    stand_on_id: str
    stand_on_candidate: str
    worst_score: float
    prefix_s: float


def _path(agent, candidate, now):
    s = agent.spec.setup
    return _vessel_path(candidate.rollout, agent.id, s.domain, s.rollout_config, now)


def _screen(agent, own, target, now, horizon):
    s = agent.spec.setup
    screen, = screen_dynamic_domains(
        own=own, targets=(target,), domain=s.domain, condition_id=s.condition_id,
        now_s=now, config=replace(s.screen_config, horizon_s=horizon),
    )
    return screen


def _prefix_ok(agent, candidate, sensed, now, steps):
    """Check non-cooperation over the entire execution prefix before committing."""
    own = _path(agent, candidate, now)
    times = agent.spec.setup.rollout_config.offsets_s[:steps+1]
    own = replace(own, states=own.states[:steps+1])
    cv = replace(sensed, states=sensed.states[:steps+1])
    if _screen(agent, own, cv, now, times[-1]).status != CLEAR:
        return False
    turn = agent.tracker.predict(sensed.vessel_id, now_s=now, offsets_s=times,
                                 model=MotionModel.CTRV)
    if turn.used_model == MotionModel.CV:
        return turn.reason == "insufficient_history"
    if turn.used_model != MotionModel.CTRV:
        return False
    states = tuple(replace(p, position_m=q.position_m, ground_velocity_mps=q.ground_velocity_mps)
                   for p, q in zip(cv.states, turn.points, strict=True))
    return _screen(agent, own, replace(cv, states=states), now, times[-1]).status == CLEAR


def _joint_screen(agent, own, other, sensed, now):
    # Preserve the observer's uncertainty, including any covariance padding.
    states = tuple(replace(p, position_m=q.position_m, ground_velocity_mps=q.ground_velocity_mps,
                           heading_rad=q.heading_rad)
                   for p, q in zip(sensed.states, other.states, strict=True))
    return _screen(agent, own, replace(sensed, states=states), now,
                   agent.spec.setup.screen_config.horizon_s)


def _cost(agent, candidate, screen):
    s = agent.spec.setup
    return _metrics(candidate.rollout, agent.route, s.profile, s.limits,
                    s.rollout_config, s.weights, (screen,)).score


def negotiate(agents, decisions, now, steps):
    """Explicit central simulation contract. Preserve independent plans for audit."""
    if len(agents) != 2:
        return None
    roles = {}
    for agent in agents:
        d = decisions[agent.id]
        if (not d.complete or d.pending_without_duty or len(d.contacts) != 1
                or d.plan.status == PlanStatus.REVIEW or len(d.plan.encounters.assessments) != 1
                or agent.spec.config.prediction_model != MotionModel.CV):
            return None
        assessment = d.plan.encounters.assessments[0]
        if assessment.review_required or assessment.conservative_assumption:
            return None
        roles[assessment.own_responsibility] = agent
    if set(roles) != {Responsibility.GIVE_WAY, Responsibility.STAND_ON}:
        return None
    g, s = roles[Responsibility.GIVE_WAY], roles[Responsibility.STAND_ON]
    dg, ds = decisions[g.id], decisions[s.id]
    if dg.plan.status != PlanStatus.RANKED or ds.plan.status != PlanStatus.NO_ELIGIBLE:
        return None
    seen_s, seen_g = dg.contacts[0].path, ds.contacts[0].path
    if g.spec.setup.rollout_config.offsets_s != s.spec.setup.rollout_config.offsets_s:
        return None
    for peer, path in ((s, seen_s), (g, seen_g)):
        if peer.spec.setup.rollout_config.heading_error_bound_rad is None:
            return None
        pose = peer.pose(now)
        if (path.vessel_id != peer.id or path.observed_at_s != now or not path.states
                or path.states[0].position_m != pose.position_m
                or path.states[0].ground_velocity_mps != pose.ground_velocity_mps
                or path.states[0].heading_rad != pose.heading_rad
                or any(p.position_error_bound_m is None or p.heading_error_bound_rad is None
                       for p in path.states)):
            return None
    offers = [(c, _path(g, c, now)) for c in dg.plan.candidates
              if c.status == CandidateStatus.ELIGIBLE and _prefix_ok(g, c, seen_s, now, steps)]
    choices = []
    for b in ds.plan.candidates:
        if (b.status != CandidateStatus.BLOCKED
                or b.motion_gate.status != GateStatus.PASS
                or b.static_gate.status != GateStatus.PASS
                or len(b.rule_gates) != 1 or b.rule_gates[0].result.status != GateStatus.PASS
                or len(b.traffic) != 1 or b.traffic[0].status != ScreenStatus.POTENTIAL_CONFLICT
                or not _prefix_ok(s, b, seen_g, now, steps)):
            continue
        pb = _path(s, b, now)
        valid = []
        for a, pa in offers:
            left = _joint_screen(g, pa, pb, seen_s, now)
            right = _joint_screen(s, pb, pa, seen_g, now)
            if left.status == right.status == CLEAR:
                score = max(a.metrics.score, _cost(g, a, left)) + _cost(s, b, right)
                valid.append((score, a.intent.candidate_id, a))
        for first, second in combinations(sorted(valid), 2):
            if first[2].rollout == second[2].rollout:
                continue
            key = (second[0], first[0], b.intent.candidate_id, first[1], second[1])
            choices.append((key, first[2], b))
    if not choices:
        return None
    key, a, b = min(choices, key=lambda row: row[0])
    contract = Contract(g.id, key[3:], s.id, key[2], key[0],
                        steps*g.spec.setup.rollout_config.step_s)
    return {g.id: replace(dg, chosen=a, contract=contract),
            s.id: replace(ds, chosen=b, contract=contract)}
