"""P5.7 synchronous, decentralized multi-vessel MMG research simulator.

Every participant plans from a current local observation, not other actors'
future commands. A separate fleet supervisor checks proposed replay steps
atomically. Optional P5.13 coordination shares proposals only in the supervisor.
A simulator halt is not an operational emergency manoeuvre.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from itertools import combinations
from math import hypot, isfinite

from shipnav.global_planner.route_tracking import cumulative_route_lengths, wrap_angle_rad
from shipnav.local_planner.colregs import (
    EncounterAssessor,
    EncounterConfig,
    EncounterType,
    EncounterVessel,
    Responsibility,
)
from shipnav.local_planner.dynamic_domain import (
    DomainState,
    VesselPath,
    screen_dynamic_domains,
)
from shipnav.local_planner.encounter_continuity import ContinuingEncounterAssessor
from shipnav.local_planner.target_tracking import TargetTracker, TrackingConfig
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.local_planner.trajectory_planner import (
    Actuators,
    CandidateEvaluation,
    CandidateStatus,
    GateStatus,
    LocalPlan,
    PlanningContact,
    PlanStatus,
    RolloutPoint,
    RouteReference,
    _ground,
    _motion_reason,
    _static_gate,
)
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.simulation.closed_loop_colav import (
    CLEAR,
    ClearanceCheck,
    ClosedLoopConfig,
    EncounterCycleTrace,
    Phase,
    Sensor,
    SimulationSetup,
    SimulationStatus,
    TrackCycle,
    TruthPose,
    _clearance_guard,
    _min_relative_distance,
    _replay_matches,
    _route_metrics,
    _run_plan,
    _track_contacts,
)
from shipnav.simulation.scenario_mpc import Contract, negotiate


@dataclass(frozen=True)
class FleetParticipant:
    setup: SimulationSetup
    config: ClosedLoopConfig
    tracking: TrackingConfig
    encounter: EncounterConfig
    sensor: Sensor

    def __post_init__(self) -> None:
        if not callable(self.sensor):
            raise ValueError("each participant requires a current-observation sensor")


@dataclass(frozen=True)
class FleetConfig:
    execution_steps: int
    max_cycles: int
    max_vessels: int
    minimum_truth_hull_gap_m: float
    residual_replan_fraction: float | None = None
    cooperative_mpc: bool = False

    def __post_init__(self) -> None:
        if type(self.cooperative_mpc) is not bool:
            raise ValueError("cooperation requires explicit boolean opt-in")
        if self.residual_replan_fraction is not None and not 0 < self.residual_replan_fraction < 1:
            raise ValueError("residual refresh fraction must lie strictly between zero and one")
        if any(type(x) is not int or x < 1 for x in (
            self.execution_steps, self.max_cycles, self.max_vessels
        )):
            raise ValueError("finite positive fleet budgets required")
        if (self.max_vessels < 2 or not isfinite(self.minimum_truth_hull_gap_m)
                or self.minimum_truth_hull_gap_m < 0):
            raise ValueError("at least two vessels and explicit nonnegative truth margin required")


@dataclass(frozen=True)
class FleetEvent:
    time_s: float
    reason: str
    vessel_id: str | None = None
    peer_id: str | None = None
    value: float | None = None


@dataclass(frozen=True)
class AgentCycle:
    vessel_id: str
    profile_id: str
    plan_status: PlanStatus
    preferred_candidate_id: str | None
    phase: Phase
    tracks: tuple[TrackCycle, ...]
    encounters: tuple[tuple[str, str, str], ...]
    continuation: tuple[EncounterCycleTrace, ...]
    clearance: tuple[ClearanceCheck, ...]
    pending_ids: tuple[str, ...]
    joint_resolution: str
    rule_gates: tuple[tuple[str, str, str], ...]
    traffic_gates: tuple[tuple[str, str], ...]
    cross_track_m: float
    course_error_rad: float | None
    candidate_count: int = 0
    rule_compatible_count: int = 0
    traffic_conflicts_after_rules: int = 0
    contract: Contract | None = None


@dataclass(frozen=True)
class FleetCycle:
    start_s: float
    end_s: float
    committed_steps: int
    agents: tuple[AgentCycle, ...]
    minimum_truth_gap_m: float | None
    maximum_position_residual_m: float | None
    maximum_heading_residual_rad: float | None
    event: FleetEvent | None
    refresh: FleetEvent | None = None


@dataclass(frozen=True)
class AgentHistory:
    vessel_id: str
    profile_id: str
    phase: Phase
    pending_ids: tuple[str, ...]
    active_overtaking_ids: tuple[str, ...]
    final_cross_track_m: float
    executed: tuple[RolloutPoint, ...]


@dataclass(frozen=True)
class FleetResult:
    status: SimulationStatus
    reason: str
    end_s: float
    cycles: tuple[FleetCycle, ...]
    agents: tuple[AgentHistory, ...]
    minimum_truth_gap_m: float | None
    event: FleetEvent | None


@dataclass
class _Agent:
    spec: FleetParticipant
    tracker: TargetTracker
    assessor: EncounterAssessor
    model: object
    state: ShipState
    current: Actuators
    route: RouteReference
    cumulative: Sequence[float]
    executed: list[RolloutPoint]
    cross_track: float
    course_error: float | None
    pending: set[str] = field(default_factory=set)
    ever_avoided: bool = False
    stable_rejoin: int = 0
    phase: Phase = Phase.TRACKING

    @property
    def id(self) -> str:
        return self.spec.setup.own_id

    def pose(self, now: float) -> TruthPose:
        return TruthPose(self.id, now, (self.state.x_m, self.state.y_m), _ground(self.state),
                         self.state.heading_rad, self.spec.setup.domain.hull,
                         self.spec.setup.own_status)


@dataclass(frozen=True)
class _Decision:
    plan: LocalPlan
    chosen: CandidateEvaluation | None
    contacts: tuple[PlanningContact, ...]
    tracks: tuple[TrackCycle, ...]
    clearance: tuple[ClearanceCheck, ...]
    complete: bool
    pending_without_duty: bool
    contract: Contract | None = None


def _initialize(spec: FleetParticipant) -> _Agent:
    setup, cfg = spec.setup, spec.config
    state = setup.initial.model_copy(deep=True)
    cumulative = cumulative_route_lengths(setup.route.points_m)
    route, _, xte, course = _route_metrics(setup.route, cumulative, state)
    assessor = (EncounterAssessor(spec.encounter) if cfg.continuation_policy is None else
                ContinuingEncounterAssessor(spec.encounter, cfg.continuation_policy))
    return _Agent(
        spec, TargetTracker(spec.tracking), assessor, create_dynamics_model(setup.profile),
        state, setup.current, route, cumulative,
        [RolloutPoint(setup.now_s, state.model_copy(deep=True), _ground(state), setup.current)],
        xte, course,
    )


def _validate_specs(specs: Sequence[FleetParticipant], fleet: FleetConfig) -> None:
    if not 2 <= len(specs) <= fleet.max_vessels:
        raise ValueError("fleet roster outside explicit vessel budget")
    if len({s.setup.own_id for s in specs}) != len(specs):
        raise ValueError("unique vessel IDs required")
    start, step = specs[0].setup.now_s, specs[0].setup.rollout_config.step_s
    profiles = {}
    densities = set()
    depths = set()
    for s in specs:
        setup, cfg = s.setup, s.config
        profile = setup.profile
        if (setup.now_s != start or setup.rollout_config.step_s != step
                or cfg.execution_steps != fleet.execution_steps
                or cfg.max_cycles != fleet.max_cycles
                or cfg.recovery_execution_steps not in (None, fleet.execution_steps)
                or fleet.execution_steps >= len(setup.rollout_config.offsets_s)-1
                or s.tracking.max_extrapolation_s < setup.rollout_config.horizon_s):
            raise ValueError("common clock/prefix/budget and adequate individual horizon required")
        if profile.profile_id in profiles and profiles[profile.profile_id] != profile:
            raise ValueError("one profile ID cannot denote different parameter sets")
        profiles[profile.profile_id] = profile
        if profile.loading is None:
            raise ValueError("fleet requires explicit profile loading and density")
        densities.add(profile.loading.water_density_kg_m3)
        depths.add(None if profile.resistance_h_over_t is None else
                   round(profile.loading.draft_m*profile.resistance_h_over_t, 6))
        if _motion_reason(setup.initial, setup.current, setup.limits) is not None:
            raise ValueError("initial vessel outside own motion limits")
    if len(densities) != 1 or len(depths) != 1:
        raise ValueError("fleet must share water density and declared depth condition")


def _decide(a: _Agent, poses: tuple[TruthPose, ...], now: float) -> _Decision:
    setup, cfg = a.spec.setup, a.spec.config
    others = tuple(p for p in poses if p.vessel_id != a.id)
    snapshot = a.spec.sensor(now, a.state.model_copy(deep=True), others)
    contacts, tracks, complete = _track_contacts(
        a.tracker, snapshot, setup, cfg, now, {p.vessel_id for p in others}
    )
    # A target may not be substituted with a different hull envelope in this
    # exact synthetic roster, even if that smaller envelope would pass gates.
    actual_hulls = {p.vessel_id: p.hull for p in others}
    complete = complete and all(c.path.hull == actual_hulls.get(c.path.vessel_id)
                                for c in contacts)

    def plan_now() -> LocalPlan:
        return _run_plan(setup, a.state, a.current, a.route, a.assessor, contacts,
                         now, complete, cfg.joint_mode)

    plan = plan_now()
    lookup = {c.path.vessel_id: c for c in contacts}
    checks = []
    released = False
    for evidence in snapshot.clearance:
        checked = _clearance_guard(evidence, lookup.get(evidence.target_id), a.state, setup,
                                   cfg, a.assessor, plan, now, complete)
        checks.append(checked)
        episode = (isinstance(a.assessor, ContinuingEncounterAssessor)
                   and a.assessor.has_episode(a.id, evidence.target_id))
        if checked.accepted and (episode or a.assessor.active_duty(a.id, evidence.target_id)):
            a.assessor.confirm_past_and_clear(a.id, evidence.target_id, assessed_at_s=now)
            released = True
    if released:
        plan = plan_now()
    cleared = {c.target_id for c in checks if c.accepted}
    roles = {r.target_id: r.own_responsibility for r in plan.encounters.assessments}
    a.pending.update(t for t, role in roles.items()
                     if role not in (Responsibility.NONE, Responsibility.UNRESOLVED))
    a.ever_avoided |= bool(a.pending)
    a.pending.difference_update(t for t in cleared if roles.get(t) == Responsibility.NONE)
    pending_without_duty = any(roles.get(t) in (None, Responsibility.NONE) for t in a.pending)
    if a.pending:
        a.phase, a.stable_rejoin = Phase.AVOIDING, 0
    elif a.ever_avoided and a.phase != Phase.REJOINED:
        a.phase = Phase.RECOVERING
    chosen = next((c for c in plan.candidates
                   if c.intent.candidate_id == plan.preferred_candidate_id), None)
    return _Decision(plan, chosen, contacts, tracks, tuple(checks), complete,
                     pending_without_duty)


def _decisions_event(
    agents: Sequence[_Agent], decisions: dict[str, _Decision], now: float,
) -> tuple[SimulationStatus, FleetEvent] | None:
    contracts = [getattr(decisions[a.id], "contract", None) for a in agents]
    if any(contracts):
        contract = contracts[0]
        if (len(agents) != 2 or contract is None or contracts[1] != contract
                or {contract.give_way_id, contract.stand_on_id} != {a.id for a in agents}
                or any(decisions[a.id].chosen is None for a in agents)
                or decisions[contract.give_way_id].chosen.intent.candidate_id != contract.offers[0]
                or decisions[contract.stand_on_id].chosen.intent.candidate_id
                != contract.stand_on_candidate):
            return SimulationStatus.REVIEW_HALT, FleetEvent(now, "inconsistent_contract")
    for a in agents:
        d = decisions[a.id]
        if not d.complete or d.pending_without_duty or d.plan.status == PlanStatus.REVIEW:
            return SimulationStatus.REVIEW_HALT, FleetEvent(now, "local_review_required", a.id)
        if (any(contracts) and d.contract.stand_on_id == a.id
                and d.plan.status == PlanStatus.NO_ELIGIBLE
                and d.chosen.status == CandidateStatus.BLOCKED):
            continue
        if d.plan.status != PlanStatus.RANKED or d.chosen is None:
            return SimulationStatus.NO_ELIGIBLE, FleetEvent(now, "no_local_preference", a.id)
        if d.chosen.status != CandidateStatus.ELIGIBLE:
            return SimulationStatus.REVIEW_HALT, FleetEvent(
                now, "local_candidate_not_eligible", a.id
            )
    allowed = {(Responsibility.NONE, Responsibility.NONE),
               (Responsibility.MUTUAL_HEAD_ON, Responsibility.MUTUAL_HEAD_ON),
               (Responsibility.GIVE_WAY, Responsibility.STAND_ON),
               (Responsibility.STAND_ON, Responsibility.GIVE_WAY)}
    assessments = {a.id: {r.target_id: r
                          for r in decisions[a.id].plan.encounters.assessments} for a in agents}
    allowed_types = {(EncounterType.NONE, EncounterType.NONE),
                     (EncounterType.HEAD_ON, EncounterType.HEAD_ON),
                     (EncounterType.CROSSING_GIVE_WAY, EncounterType.CROSSING_STAND_ON),
                     (EncounterType.CROSSING_STAND_ON, EncounterType.CROSSING_GIVE_WAY),
                     (EncounterType.OVERTAKING, EncounterType.OVERTAKING)}
    # Supervisor only: bilateral disagreement is an explicit review, not a
    # message to a planner or an invitation to override another local decision.
    for a, b in combinations(agents, 2):
        left, right = assessments[a.id].get(b.id), assessments[b.id].get(a.id)
        if (left is None or right is None
                or (left.own_responsibility, right.own_responsibility) not in allowed
                or (left.encounter, right.encounter) not in allowed_types
                or (left.encounter == EncounterType.OVERTAKING and (
                    left.overtaking_vessel_id not in (a.id, b.id)
                    or left.overtaking_vessel_id != right.overtaking_vessel_id))):
            return SimulationStatus.REVIEW_HALT, FleetEvent(
                now, "bilateral_responsibility_disagreement", a.id, b.id
            )
    return None


def _actual_path(a: _Agent, next_point: RolloutPoint) -> VesselPath:
    setup = a.spec.setup
    return VesselPath(a.id, a.executed[-1].time_s, setup.domain.hull, tuple(
        DomainState.from_ship_state(
            p.state, time_s=p.time_s, ground_velocity_mps=p.ground_velocity_mps,
            position_error_bound_m=setup.rollout_config.position_error_bound_m,
            heading_error_bound_rad=setup.rollout_config.heading_error_bound_rad,
        ) for p in (a.executed[-1], next_point)
    ), setup.profile.profile_id)


def _pair_gap(a: _Agent, b: _Agent, proposed: dict[str, RolloutPoint] | None) -> float:
    def relative(p: RolloutPoint, q: RolloutPoint):
        return q.state.x_m-p.state.x_m, q.state.y_m-p.state.y_m
    start = relative(a.executed[-1], b.executed[-1])
    end = start if proposed is None else relative(proposed[a.id], proposed[b.id])
    return (_min_relative_distance(start, end)
            - a.spec.setup.domain.hull.bounding_radius_m
            - b.spec.setup.domain.hull.bounding_radius_m)


def _monitor(
    agents: Sequence[_Agent], decisions: dict[str, _Decision],
    proposed: dict[str, RolloutPoint], i: int, fleet: FleetConfig,
    refreshes: list[FleetEvent],
) -> tuple[FleetEvent | None, float | None, float, float]:
    """Independent all-pair chord, actual domain, and directed residual checks."""
    now = agents[0].executed[-1].time_s
    end = proposed[agents[0].id].time_s
    paths = {a.id: _actual_path(a, proposed[a.id]) for a in agents}
    gap = min(_pair_gap(a, b, proposed) for a, b in combinations(agents, 2))
    if gap <= fleet.minimum_truth_hull_gap_m:
        a, b = min(combinations(agents, 2), key=lambda pair: _pair_gap(*pair, proposed))
        return FleetEvent(end, "fleet_truth_hull_margin_failed", a.id, b.id, gap), gap, 0, 0
    max_position, max_heading = 0.0, 0.0
    for a in agents:
        setup, cfg = a.spec.setup, a.spec.config
        dt = end-now
        screen_cfg = replace(setup.screen_config, horizon_s=dt)
        if _static_gate(paths[a.id], setup.domain, setup.water, setup.condition_id,
                        screen_cfg).status != GateStatus.PASS:
            return FleetEvent(end, "actual_static_gate_failed", a.id), gap, 0, 0
        peers = tuple(b for b in agents if b.id != a.id)
        screens = screen_dynamic_domains(
            own=paths[a.id], targets=tuple(paths[b.id] for b in peers), domain=setup.domain,
            condition_id=setup.condition_id, now_s=now, config=screen_cfg,
        )
        for s in screens:
            if s.status != CLEAR:
                return FleetEvent(end, "actual_directional_domain_gate_failed",
                                  a.id, s.target_id), gap, 0, 0
        contacts = {c.path.vessel_id: c.path for c in decisions[a.id].contacts}
        for b in peers:
            path = contacts.get(b.id)
            if path is None or len(path.states) <= i+1:
                return FleetEvent(end, "peer_prediction_unavailable", a.id, b.id), gap, 0, 0
            for actual, expected in zip(paths[b.id].states, path.states[i:i+2]):
                if abs(actual.time_s-expected.time_s) > 1e-9:
                    return FleetEvent(end, "peer_prediction_grid_mismatch", a.id, b.id), gap, 0, 0
                bound = expected.position_padding_m(setup.screen_config.covariance_scale)
                error = hypot(actual.position_m[0]-expected.position_m[0],
                              actual.position_m[1]-expected.position_m[1])
                max_position = max(max_position, error)
                if bound is None or error > bound+cfg.replay_numeric_tolerance:
                    return FleetEvent(actual.time_s, "peer_position_bound_exceeded",
                                      a.id, b.id, error), gap, error, max_heading
                threshold = fleet.residual_replan_fraction
                if threshold is not None and bound > 0 and error >= threshold*bound:
                    refreshes.append(FleetEvent(actual.time_s, "position_refresh",
                                                a.id, b.id, error/bound))
                if (actual.heading_rad is None or expected.heading_rad is None
                        or expected.heading_error_bound_rad is None):
                    return FleetEvent(end, "peer_heading_bound_unavailable",
                                      a.id, b.id), gap, max_position, max_heading
                error = abs(wrap_angle_rad(actual.heading_rad-expected.heading_rad))
                max_heading = max(max_heading, error)
                if error > expected.heading_error_bound_rad+cfg.replay_numeric_tolerance:
                    return FleetEvent(actual.time_s, "peer_heading_bound_exceeded",
                                      a.id, b.id, error), gap, max_position, error
                limit = expected.heading_error_bound_rad
                if threshold is not None and limit > 0 and error >= threshold*limit:
                    refreshes.append(FleetEvent(actual.time_s, "heading_refresh",
                                                a.id, b.id, error/limit))
    return None, gap, max_position, max_heading


def _agent_cycle(a: _Agent, d: _Decision) -> AgentCycle:
    chosen = d.chosen
    compatible = [c for c in d.plan.candidates
                  if c.motion_gate.status == c.static_gate.status == GateStatus.PASS
                  and len(c.rule_gates) == len(d.contacts)
                  and all(g.result.status == GateStatus.PASS for g in c.rule_gates)]
    return AgentCycle(
        a.id, a.spec.setup.profile.profile_id, d.plan.status, d.plan.preferred_candidate_id,
        a.phase, d.tracks, tuple((r.target_id, str(r.encounter), str(r.own_responsibility))
                                for r in d.plan.encounters.assessments),
        tuple(EncounterCycleTrace(
            r.target_id, str(r.continuation.instantaneous_encounter),
            r.continuation.instantaneous_reason, r.continuation.acquired_at_s,
            r.continuation.retained, r.reason, r.continuation.reference_heading_rad,
            r.continuation.reference_course_rad, len(r.continuation.committed_motion),
        ) for r in d.plan.encounters.assessments if r.continuation is not None),
        d.clearance, tuple(sorted(a.pending)), d.plan.joint_resolution,
        () if chosen is None else tuple((g.target_id, str(g.result.status), g.result.reason)
                                        for g in chosen.rule_gates),
        () if chosen is None else tuple((g.target_id, str(g.status)) for g in chosen.traffic),
        a.cross_track, a.course_error, len(d.plan.candidates), len(compatible),
        sum(any(g.status == ScreenStatus.POTENTIAL_CONFLICT for g in c.traffic)
            for c in compatible), d.contract,
    )


def _update_rejoin(a: _Agent, samples_per_cycle: int = 1) -> None:
    cfg = a.spec.config
    if a.pending or not a.ever_avoided:
        return
    if (a.cross_track <= cfg.rejoin_cross_track_m and a.course_error is not None
            and a.course_error <= cfg.rejoin_course_error_rad):
        a.stable_rejoin += 1
        stable = a.stable_rejoin >= cfg.rejoin_cycles*samples_per_cycle
        a.phase = Phase.REJOINED if stable else Phase.RECOVERING
    else:
        a.stable_rejoin, a.phase = 0, Phase.RECOVERING


def run_reciprocal_colav(
    participants: Sequence[FleetParticipant], fleet: FleetConfig,
) -> FleetResult:
    """Offline synchronized observe/plan/propose/check/commit, optional central contract."""
    specs = tuple(sorted(participants, key=lambda s: s.setup.own_id))
    _validate_specs(specs, fleet)
    agents = tuple(_initialize(s) for s in specs)
    now = specs[0].setup.now_s
    step = specs[0].setup.rollout_config.step_s
    status, event = SimulationStatus.BUDGET_COMPLETE, None
    cycles = []
    global_gap = min(_pair_gap(a, b, None) for a, b in combinations(agents, 2))
    for a, b in combinations(agents, 2):
        gap = _pair_gap(a, b, None)
        if gap <= fleet.minimum_truth_hull_gap_m:
            status = SimulationStatus.MONITOR_HALT
            event = FleetEvent(now, "initial_fleet_truth_hull_margin_failed", a.id, b.id, gap)
            break
    for _ in range(fleet.max_cycles):
        if event is not None:
            break
        start = now
        # A common immutable observation epoch. No model is stepped here.
        poses = tuple(a.pose(now) for a in agents)
        decisions = {a.id: _decide(a, poses, now) for a in agents}
        refresh = None
        if fleet.cooperative_mpc:
            agreement = negotiate(agents, decisions, now, fleet.execution_steps)
            if agreement is not None:
                decisions = agreement
        failure = _decisions_event(agents, decisions, now)
        committed, cycle_gap, max_position, max_heading = 0, None, None, None
        if failure is not None:
            status, event = failure
        else:
            for i in range(fleet.execution_steps):
                proposed = {}
                observed = {}
                for a in agents:
                    chosen = decisions[a.id].chosen
                    assert chosen is not None
                    reference = chosen.rollout[i+1]
                    try:
                        dt = reference.time_s-now
                        if abs(dt-step) > 1e-9:
                            raise ValueError("common execution grid mismatch")
                        actual = a.model.step(a.state.model_copy(deep=True),
                                              reference.actuators.rudder_rad,
                                              reference.actuators.shaft_rps, dt)
                        if (not _replay_matches(actual, reference.state,
                                                a.spec.config.replay_numeric_tolerance)
                                or _motion_reason(actual, reference.actuators,
                                                  a.spec.setup.limits) is not None):
                            raise ValueError("replay/state constraint failure")
                    except Exception as exc:
                        status = SimulationStatus.REPLAY_HALT
                        event = FleetEvent(now+step, f"agent_replay:{type(exc).__name__}", a.id)
                        break
                    proposed[a.id] = RolloutPoint(reference.time_s, actual.model_copy(deep=True),
                                                  _ground(actual), reference.actuators)
                    observed[a.id] = EncounterVessel(
                        a.id, (actual.x_m, actual.y_m), _ground(actual), actual.heading_rad,
                        reference.time_s, a.spec.setup.own_status,
                    )
                    if isinstance(a.assessor, ContinuingEncounterAssessor):
                        why = a.assessor.committed_motion_reason(observed[a.id])
                        if why is not None:
                            status = SimulationStatus.MONITOR_HALT
                            event = FleetEvent(reference.time_s, why, a.id)
                            break
                if event is not None:
                    break
                requests: list[FleetEvent] = []
                event, gap, pos, heading = _monitor(agents, decisions, proposed, i, fleet,
                                                    requests)
                if event is not None:
                    status = SimulationStatus.MONITOR_HALT
                    break
                # Commit every participant or none; no agent has seen another
                # agent's proposed state in its planning callback.
                for a in agents:
                    p = proposed[a.id]
                    a.executed.append(p)
                    a.state, a.current = p.state, p.actuators
                    if isinstance(a.assessor, ContinuingEncounterAssessor):
                        a.assessor.record_committed(observed[a.id])
                    a.route, _, a.cross_track, a.course_error = _route_metrics(
                        a.route, a.cumulative, a.state
                    )
                now = proposed[agents[0].id].time_s
                committed += 1
                cycle_gap = gap if cycle_gap is None else min(cycle_gap, gap)
                global_gap = gap if global_gap is None else min(global_gap, gap)
                max_position = pos if max_position is None else max(max_position, pos)
                max_heading = heading if max_heading is None else max(max_heading, heading)
                if fleet.residual_replan_fraction is not None:
                    # Short prefixes cannot shorten the required stable recovery time.
                    for a in agents:
                        _update_rejoin(a, fleet.execution_steps)
                if requests and committed < fleet.execution_steps:
                    refresh = max(requests, key=lambda request: request.value)
                    break
        if event is None:
            if fleet.residual_replan_fraction is None:
                for a in agents:
                    _update_rejoin(a)
            if (any(a.ever_avoided for a in agents)
                    and all(not a.pending and (not a.ever_avoided or a.phase == Phase.REJOINED)
                            for a in agents)
                    and all(a.spec.config.stop_when_rejoined for a in agents)):
                status = SimulationStatus.ROUTE_REJOINED
        cycles.append(FleetCycle(start, now, committed,
                                 tuple(_agent_cycle(a, decisions[a.id]) for a in agents),
                                 cycle_gap, max_position, max_heading, event, refresh))
        if status != SimulationStatus.BUDGET_COMPLETE:
            break
    return FleetResult(
        status, event.reason if event else ("fleet_route_rejoin" if status ==
                                            SimulationStatus.ROUTE_REJOINED else "cycle_budget"),
        now, tuple(cycles), tuple(AgentHistory(
            a.id, a.spec.setup.profile.profile_id, a.phase, tuple(sorted(a.pending)),
            tuple(b.id for b in agents if b.id != a.id and a.assessor.active_duty(a.id, b.id)),
            a.cross_track, tuple(a.executed),
        ) for a in agents), global_gap, event,
    )
