"""P7 offline recovery and event-driven, finite route alternatives."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from math import atan2, hypot, isfinite

from shipnav.global_planner.route_tracking import (
    cumulative_route_lengths,
    project_onto_polyline,
    wrap_angle_rad,
)
from shipnav.local_planner import trajectory_planner as tp
from shipnav.local_planner.colregs import Responsibility, RiskEvidence
from shipnav.local_planner.dynamic_domain import DomainState, VesselPath, screen_dynamic_domains
from shipnav.local_planner.noncooperative import alternatives
from shipnav.local_planner.traffic_screen import ScreenStatus

Revision = tuple[int, int]
Point = tuple[float, float]


@dataclass(frozen=True)
class Evidence:
    observed_s: float
    revision: Revision  # task, environment
    water: tp.StaticWater
    minimum_depth_m: float  # lower bound across the supplied water
    under_keel_m: float
    deadline_s: float
    speed_cap_mps: float
    planning_speed_mps: float
    remaining_kwh: float
    power_bound_kw: float
    source: str

    def valid(self, now, revision):
        values = (
            self.minimum_depth_m,
            self.deadline_s,
            self.speed_cap_mps,
            self.planning_speed_mps,
            self.remaining_kwh,
            self.power_bound_kw,
        )
        return (
            self.observed_s == now
            and self.revision == revision
            and isinstance(revision, tuple)
            and len(revision) == 2
            and all(type(i) is int and i >= 0 for i in revision)
            and isinstance(self.water, tp.StaticWater)
            and isinstance(self.source, str)
            and bool(self.source.strip())
            and all(type(v) in (float, int) and isfinite(v) and v > 0 for v in values)
            and type(self.under_keel_m) in (int, float)
            and isfinite(self.under_keel_m)
            and self.under_keel_m >= 0
            and self.planning_speed_mps <= self.speed_cap_mps
        )


@dataclass(frozen=True)
class RecoveryPolicy:
    observe: Callable[[float], Evidence | None]
    revision: Callable[[], Revision]
    # Optional chart-derived via chains. The current position and goal are implicit.
    vias: tuple[tuple[Point, ...], ...] = ()
    cooldown_s: float = 0

    def __post_init__(self):
        if not isfinite(self.cooldown_s) or self.cooldown_s < 0:
            raise ValueError("invalid cooldown")


@dataclass(frozen=True)
class Decision:
    risk_clear: bool
    return_feasible: bool
    route_valid: bool
    task_valid: bool

    @property
    def failed(self):
        return tuple(k for k, v in vars(self).items() if v is not True)

    @property
    def allowed(self):
        return not self.failed


@dataclass(frozen=True)
class Event:
    time_s: float
    action: str
    revision: Revision | None
    reason: str
    decision: Decision | None = None
    route: tuple[Point, ...] = ()


def projection(route, state):
    lengths = cumulative_route_lengths(route.points_m)
    index, along, foot, error = project_onto_polyline(
        route.points_m, lengths, (state.x_m, state.y_m), min_segment_index=route.start_segment_index
    )
    a, b = route.points_m[index : index + 2]
    course = atan2(b[1] - a[1], b[0] - a[0])
    velocity = tp._ground(state)
    angle = abs(wrap_angle_rad(atan2(velocity[1], velocity[0]) - course))
    return (foot, *route.points_m[index + 1 :]), lengths[-1] - along, error, angle


def route_valid(a, e):
    if e.minimum_depth_m < a.domain.geometry.draft_m + e.under_keel_m:
        return False
    points, *_ = projection(a.route, a.initial)
    states = tuple(
        DomainState(
            a.now_s + i, p, (0, 0), None, None, a.rollout_config.position_error_bound_m, None
        )
        for i, p in enumerate(points)
    )
    path = VesselPath(a.own_id, a.now_s, a.domain.hull, states, a.profile.profile_id)
    return (
        tp._static_gate(path, a.domain, e.water, a.condition_id, a.screen_config).status
        == tp.GateStatus.PASS
    )


def task_valid(a, e, points):
    """Scenario forecast, including the validated preview and remaining transit."""
    if not points or e.planning_speed_mps > a.limits.ground_speed_max_mps:
        return False
    if any(hypot(*p.ground_velocity_mps) > e.speed_cap_mps for p in points):
        return False
    _, remaining, error, _ = projection(a.route, points[-1].state)
    seconds = points[-1].time_s - a.now_s + (remaining + error) / e.planning_speed_mps
    return (
        a.now_s + seconds <= e.deadline_s and seconds * e.power_bound_kw / 3600 <= e.remaining_kwh
    )


def clear(contacts, roles, ids, pending, complete):
    return bool(
        complete
        and not pending
        and set(roles) == ids
        and {c.path.vessel_id for c in contacts} == ids
        and all(c.context.risk == RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK for c in contacts)
        and all(
            r.own_responsibility == Responsibility.NONE
            and not r.review_required
            and not r.conservative_assumption
            for r in roles.values()
        )
    )


def return_feasible(a, cfg, points, contacts, roles, envelope):
    """Recheck the actual selected preview, including servo or fallback changes."""
    motion = tp._validate_rollout(
        points, a.initial, a.current, a.limits, a.rollout_config, a.domain, a.condition_id, a.now_s
    )
    if motion.status != tp.GateStatus.PASS:
        return False
    own = tp._vessel_path(points, a.own_id, a.domain, a.rollout_config, a.now_s)
    if (
        tp._static_gate(own, a.domain, a.water, a.condition_id, a.screen_config).status
        != tp.GateStatus.PASS
    ):
        return False
    for c in contacts:
        path = c.path
        if (
            path.vessel_id not in roles
            or tp._rule_gate(roles[path.vessel_id], points, path, a.rule_config).result.status
            != tp.GateStatus.PASS
        ):
            return False
        branches = (path,) if envelope is None else (path, *alternatives(path, envelope))
        for branch in branches:
            (screen,) = screen_dynamic_domains(
                own=own,
                targets=(branch,),
                domain=a.domain,
                condition_id=a.condition_id,
                now_s=a.now_s,
                config=a.screen_config,
            )
            if screen.status != ScreenStatus.NO_NOMINAL_CONFLICT:
                return False
    # A large ship may still drift outward while turning back. Require net progress
    # and lower terminal lateral OR course error, or capture within both bands.
    _, before, x0, h0 = projection(a.route, a.initial)
    _, after, x1, h1 = projection(a.route, points[-1].state)
    captured = x1 <= cfg.rejoin_cross_track_m and h1 <= cfg.rejoin_course_error_rad
    return after < before and (
        captured or x1 < x0 or (h0 > cfg.rejoin_course_error_rad and h1 < h0)
    )


def routes(a, policy):
    """Shortest first, rooted at the observed ship, never the original departure."""
    start = (a.initial.x_m, a.initial.y_m)
    goal = a.route.points_m[-1]
    options = []
    for chain in ((), *policy.vias):
        try:
            route = tp.RouteReference((start, *chain, goal))
            length = cumulative_route_lengths(route.points_m)[-1]
        except (ValueError, TypeError):
            continue
        options.append((length, route))
    return [route for _, route in sorted(options, key=lambda item: item[0])]


class NoVerifiedPreview(ValueError):
    """The servo tried all ranked candidates without a verified preview."""


def replay_backup(ctrl, a, plan, contacts, envelope):
    """One-step backup for a rejected recovery servo. Retain both reserve floors."""
    from shipnav.local_planner.nmpc_traffic import verify
    from shipnav.simulation.fallback import minimum_gap, replay_guide

    (assessment,) = plan.encounters.assessments
    (contact,) = contacts
    paths = (contact.path, *alternatives(contact.path, envelope))
    eligible = {
        c.intent.candidate_id: c for c in plan.candidates if c.status == tp.CandidateStatus.ELIGIBLE
    }
    seed = eligible.get(plan.preferred_candidate_id)
    if seed is None:
        raise ValueError("no eligible recovery seed")
    floor = minimum_gap(verify(a, seed.rollout, assessment, paths))
    row = ctrl.log[-1]
    for key in plan.ranked_candidate_ids:
        if key not in eligible:
            continue
        candidate = eligible[key]
        try:
            reserve = max(floor, minimum_gap(verify(a, candidate.rollout, assessment, paths)))
            points, commands = replay_guide(ctrl, a, candidate.rollout)
            gap = minimum_gap(verify(a, points, assessment, paths))
            if gap < reserve:
                raise ValueError("below recovery reserve")
        except (ArithmeticError, RuntimeError, ValueError) as exc:
            row["rejected"].append(["p5_" + key, str(exc)])
            continue
        row.update(mode="p5", guide=key, reserve_m=reserve, min_gap_m=gap)
        return candidate, points, commands[:1]
    raise ValueError("no verified recovery backup")
