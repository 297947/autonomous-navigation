"""P5.5 deterministic offline receding-horizon collision-avoidance experiment.

Simulation-only. World truth is used for synthetic sensing and an independent
post-proposal monitor, never a hidden planner input or a ship control interface.
A halted simulation freezes the simulated clock; it is NOT an emergency stop.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from copy import deepcopy
from dataclasses import dataclass, replace
from enum import StrEnum
from math import atan2, cos, hypot, isfinite, pi, sin

from shipnav.global_planner.route_tracking import (
    cumulative_route_lengths,
    project_onto_polyline,
    wrap_angle_rad,
)
from shipnav.local_planner.colregs import (
    EncounterAssessor,
    EncounterConfig,
    EncounterVessel,
    NavigationContext,
    NavigationRegime,
    Responsibility,
    RiskEvidence,
    VesselStatus,
    Visibility,
)
from shipnav.local_planner.dynamic_domain import (
    DomainScreenConfig,
    DomainState,
    DynamicDomainProfile,
    Pair,
    VesselPath,
)
from shipnav.local_planner.encounter_continuity import (
    ContinuationPolicy,
    ContinuingEncounterAssessor,
)
from shipnav.local_planner.noncooperative import (
    ManeuverEnvelope,
    hold_clear,
    select_independent,
)
from shipnav.local_planner.target_tracking import (
    IngestStatus,
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
)
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.local_planner.trajectory_planner import (
    Actuators,
    CandidateStatus,
    GateStatus,
    JointPlanningMode,
    LocalPlan,
    PlanningContact,
    PlanStatus,
    RankingWeights,
    ResearchLimits,
    RolloutConfig,
    RolloutPoint,
    RouteReference,
    RuleProxyConfig,
    StaticWater,
    _ground,
    _motion_reason,
    _static_gate,
    plan_local_trajectories,
)
from shipnav.schemas.navigation import ShipState
from shipnav.schemas.vessel import HullEnvelope
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.ship_model.vessel_profile import VesselProfile
from shipnav.simulation import recovery as rec

CLEAR = ScreenStatus.NO_NOMINAL_CONFLICT


def _pair(v: Sequence[float]) -> Pair:
    if len(v) != 2 or not all(isfinite(x) for x in v):
        raise ValueError("finite ENU pair required")
    return float(v[0]), float(v[1])


@dataclass(frozen=True)
class TruthLeg:
    """Piecewise-constant ground velocity and explicit heading; not target MMG."""

    start_s: float
    ground_velocity_mps: Pair
    heading_rad: float | None

    def __post_init__(self) -> None:
        if not isfinite(self.start_s) or (
            self.heading_rad is not None and not isfinite(self.heading_rad)
        ):
            raise ValueError("finite truth timestamp/heading or unknown heading required")
        object.__setattr__(self, "ground_velocity_mps", _pair(self.ground_velocity_mps))


@dataclass(frozen=True)
class TruthPose:
    vessel_id: str
    time_s: float
    position_m: Pair
    ground_velocity_mps: Pair
    heading_rad: float | None
    hull: HullEnvelope
    status: VesselStatus


@dataclass(frozen=True)
class ScriptedVessel:
    """Independent target world, continuous centres and piecewise velocity."""

    vessel_id: str
    initial_position_m: Pair
    hull: HullEnvelope
    legs: tuple[TruthLeg, ...]
    status: VesselStatus

    def __post_init__(self) -> None:
        object.__setattr__(self, "initial_position_m", _pair(self.initial_position_m))
        object.__setattr__(self, "legs", tuple(self.legs))
        object.__setattr__(self, "status", VesselStatus(self.status))
        if (not self.vessel_id.strip() or not self.legs
                or any(b.start_s <= a.start_s for a, b in zip(self.legs, self.legs[1:]))):
            raise ValueError("truth ID and strictly increasing legs required")

    def at(self, time_s: float) -> TruthPose:
        if not isfinite(time_s) or time_s < self.legs[0].start_s:
            raise ValueError("truth time outside scenario")
        x, y = self.initial_position_m
        current = self.legs[0]
        for nxt in self.legs[1:]:
            if time_s < nxt.start_s:
                break
            dt = nxt.start_s-current.start_s
            x += dt*current.ground_velocity_mps[0]
            y += dt*current.ground_velocity_mps[1]
            current = nxt
        dt = time_s-current.start_s
        position = _pair((x+dt*current.ground_velocity_mps[0],
                          y+dt*current.ground_velocity_mps[1]))
        return TruthPose(self.vessel_id, time_s, position, current.ground_velocity_mps,
                         current.heading_rad, self.hull, self.status)

    def split_times(self, start_s: float, end_s: float) -> tuple[float, ...]:
        switches = (leg.start_s for leg in self.legs if start_s < leg.start_s < end_s)
        return (start_s, *switches, end_s)


@dataclass(frozen=True)
class SensedContact:
    observation: Observation
    heading_rad: float | None
    status: VesselStatus
    context: NavigationContext
    position_error_bound_m: float | None
    heading_error_bound_rad: float | None
    assume_constant_heading: bool
    source_reference: str

    def __post_init__(self) -> None:
        if not self.source_reference.strip():
            raise ValueError("sensor/forecast assumption source required")
        if self.heading_rad is not None and not isfinite(self.heading_rad):
            raise ValueError("invalid observed heading")
        for value, upper in ((self.position_error_bound_m, float("inf")),
                             (self.heading_error_bound_rad, pi)):
            if value is not None and (not isfinite(value) or not 0 <= value <= upper):
                raise ValueError("invalid forecast residual bound")
        object.__setattr__(self, "status", VesselStatus(self.status))


@dataclass(frozen=True)
class PastClearEvidence:
    target_id: str
    assessed_at_s: float
    source_reference: str

    def __post_init__(self) -> None:
        if (not self.target_id.strip() or not isfinite(self.assessed_at_s)
                or not self.source_reference.strip()):
            raise ValueError("explicit independent clearance evidence required")


@dataclass(frozen=True)
class SensorSnapshot:
    contacts: tuple[SensedContact, ...]
    complete: bool
    clearance: tuple[PastClearEvidence, ...] = ()

    def __post_init__(self) -> None:
        object.__setattr__(self, "contacts", tuple(self.contacts))
        object.__setattr__(self, "clearance", tuple(self.clearance))
        ids = [c.observation.target_id for c in self.contacts]
        clearance_ids = [c.target_id for c in self.clearance]
        if len(set(ids)) != len(ids) or len(set(clearance_ids)) != len(clearance_ids):
            raise ValueError("duplicate sensor or clearance record")


# Receives only present synthetic truth samples, no future trajectory.
Sensor = Callable[[float, ShipState, tuple[TruthPose, ...]], SensorSnapshot]


@dataclass(frozen=True)
class SimulationSetup:
    profile: VesselProfile
    domain: DynamicDomainProfile
    condition_id: str
    initial: ShipState
    current: Actuators
    own_id: str
    route: RouteReference
    limits: ResearchLimits
    rollout_config: RolloutConfig
    screen_config: DomainScreenConfig
    rule_config: RuleProxyConfig
    weights: RankingWeights
    water: StaticWater | None
    now_s: float
    navigation_regime: NavigationRegime
    visibility: Visibility
    own_status: VesselStatus
    zero_current_no_wind: bool

    def __post_init__(self) -> None:
        if not isfinite(self.now_s) or not self.own_id.strip():
            raise ValueError("finite simulation start and own ID required")
        if self.zero_current_no_wind is not True:
            raise ValueError("P5.5 requires explicit zero-current/no-wind scope")


@dataclass(frozen=True)
class ClosedLoopConfig:
    execution_steps: int
    max_cycles: int
    prediction_model: MotionModel
    clearance_margin_m: float
    minimum_opening_speed_mps: float
    rejoin_cross_track_m: float
    rejoin_course_error_rad: float
    rejoin_cycles: int
    replay_numeric_tolerance: float
    stop_when_rejoined: bool = True
    recovery_execution_steps: int | None = None
    continuation_policy: ContinuationPolicy | None = None
    joint_mode: JointPlanningMode = JointPlanningMode.PAIRWISE_REVIEW

    def __post_init__(self) -> None:
        if any(type(v) is not int or v < 1 for v in (
            self.execution_steps, self.max_cycles, self.rejoin_cycles
        )):
            raise ValueError("positive integer prefix, cycle and rejoin budgets required")
        if self.recovery_execution_steps is not None and (
            type(self.recovery_execution_steps) is not int or self.recovery_execution_steps < 1
        ):
            raise ValueError("positive integer recovery prefix required")
        if not all(isfinite(v) and v > 0 for v in (
            self.clearance_margin_m, self.minimum_opening_speed_mps,
            self.rejoin_cross_track_m, self.rejoin_course_error_rad,
            self.replay_numeric_tolerance,
        )) or self.rejoin_course_error_rad >= pi/2:
            raise ValueError("positive finite simulation tolerances required")
        object.__setattr__(self, "prediction_model", MotionModel(self.prediction_model))
        object.__setattr__(self, "joint_mode", JointPlanningMode(self.joint_mode))


class Phase(StrEnum):
    TRACKING = "route_tracking"
    AVOIDING = "avoidance_pending_clearance"
    RECOVERING = "route_recovery"
    REJOINED = "route_rejoined"
    SUSPENDED = "recovery_suspended"


class SimulationStatus(StrEnum):
    BUDGET_COMPLETE = "cycle_budget_completed"
    ROUTE_REJOINED = "route_rejoined_in_simulation"
    REVIEW_HALT = "review_halt"
    NO_ELIGIBLE = "no_conditionally_eligible_candidate"
    MONITOR_HALT = "truth_or_execution_monitor_halt"
    REPLAY_HALT = "mmg_replay_halt"


@dataclass(frozen=True)
class TrackCycle:
    target_id: str
    ingest: str
    prediction_status: str
    used_model: str | None
    reason: str


@dataclass(frozen=True)
class ClearanceCheck:
    target_id: str
    accepted: bool
    reason: str
    source_reference: str


@dataclass(frozen=True)
class MonitorEvent:
    time_s: float
    reason: str
    target_id: str | None = None
    attempted_hull_gap_bound_m: float | None = None
    prediction_error_m: float | None = None


@dataclass(frozen=True)
class EncounterCycleTrace:
    target_id: str
    instantaneous_encounter: str
    instantaneous_reason: str
    episode_start_s: float
    retained: bool
    effective_reason: str
    reference_heading_rad: float
    reference_course_rad: float
    committed_sample_count: int


@dataclass(frozen=True)
class CycleRecord:
    start_s: float
    end_s: float
    phase: Phase
    tracks: tuple[TrackCycle, ...]
    plan_status: PlanStatus | None
    ranked_candidate_ids: tuple[str, ...]
    selected_candidate_id: str | None
    encounters: tuple[tuple[str, str, str], ...]
    clearance: tuple[ClearanceCheck, ...]
    pending_clearance_ids: tuple[str, ...]
    committed_steps: int
    cross_track_m: float
    along_route_m: float
    course_error_rad: float | None
    minimum_truth_hull_gap_bound_m: float | None
    maximum_truth_prediction_error_m: float | None
    monitor: MonitorEvent | None
    continuation_trace: tuple[EncounterCycleTrace, ...] = ()
    joint_resolution: str = "pairwise_review_default"
    selected_rule_gates: tuple[tuple[str, str, str], ...] = ()
    selected_traffic_gates: tuple[tuple[str, str], ...] = ()


@dataclass(frozen=True)
class ClosedLoopResult:
    status: SimulationStatus
    reason: str
    phase: Phase
    profile_id: str
    cycles: tuple[CycleRecord, ...]
    executed: tuple[RolloutPoint, ...]
    active_overtaking_ids: tuple[str, ...]
    pending_clearance_ids: tuple[str, ...]
    minimum_truth_hull_gap_bound_m: float | None
    maximum_cross_track_m: float
    final_cross_track_m: float
    final_along_route_m: float
    servo_diagnostics: tuple[dict, ...] = ()
    recovery_events: tuple[rec.Event, ...] = ()


def _track_contacts(
    tracker: TargetTracker, snapshot: SensorSnapshot, setup: SimulationSetup,
    config: ClosedLoopConfig, now: float, expected_ids: set[str],
) -> tuple[tuple[PlanningContact, ...], tuple[TrackCycle, ...], bool]:
    result, records = [], []
    supplied_ids = {c.observation.target_id for c in snapshot.contacts}
    # Simulation roster cross-check: a missing known/truth-world contact cannot
    # be interpreted as absence of traffic. The planner does not see future truth.
    complete = snapshot.complete and supplied_ids == expected_ids
    for sensed in snapshot.contacts:
        obs = sensed.observation
        ingested = tracker.ingest(obs, received_at_s=now)
        prediction = tracker.predict(obs.target_id, now_s=now,
                                     offsets_s=setup.rollout_config.offsets_s,
                                     model=config.prediction_model)
        records.append(TrackCycle(
            obs.target_id, str(ingested), prediction.status,
            None if prediction.used_model is None else str(prediction.used_model),
            prediction.reason,
        ))
        if ingested != IngestStatus.ACCEPTED or obs.observed_at_s != now:
            # Retain tracker history, but do not pass an older accepted track
            # as though it matched this rejected or delayed observation.
            complete = False
            continue
        n = len(prediction.points)
        heading = sensed.heading_rad if sensed.assume_constant_heading else None
        path = VesselPath.from_prediction(
            prediction, headings_rad=(heading,)*n,
            heading_error_bounds_rad=(sensed.heading_error_bound_rad,)*n,
            position_error_bounds_m=(sensed.position_error_bound_m,)*n,
        )
        result.append(PlanningContact(
            EncounterVessel(obs.target_id, obs.position_m, obs.ground_velocity_mps,
                            sensed.heading_rad, obs.observed_at_s, sensed.status),
            path, sensed.context,
        ))
        if prediction.status != "predicted":
            complete = False
    for missing in sorted(expected_ids-supplied_ids):
        records.append(TrackCycle(missing, "missing", "unknown", None, "missing_snapshot_contact"))
    return tuple(result), tuple(records), complete


def _run_plan(
    setup: SimulationSetup, state: ShipState, current: Actuators, route: RouteReference,
    assessor: EncounterAssessor, contacts: tuple[PlanningContact, ...], now: float,
    complete: bool, joint_mode: JointPlanningMode,
) -> LocalPlan:
    return plan_local_trajectories(
        profile=setup.profile, domain=setup.domain, condition_id=setup.condition_id,
        initial=state, current=current, own_id=setup.own_id, route=route, limits=setup.limits,
        rollout_config=setup.rollout_config, screen_config=setup.screen_config,
        rule_config=setup.rule_config, weights=setup.weights, assessor=assessor,
        contacts=contacts, water=setup.water, now_s=now, traffic_snapshot_complete=complete,
        zero_current_no_wind=setup.zero_current_no_wind, navigation_regime=setup.navigation_regime,
        visibility=setup.visibility, own_status=setup.own_status, joint_mode=joint_mode,
    )


def _clearance_guard(
    evidence: PastClearEvidence, contact: PlanningContact | None, state: ShipState,
    setup: SimulationSetup, config: ClosedLoopConfig, assessor: EncounterAssessor,
    plan: LocalPlan, now: float, complete: bool,
) -> ClearanceCheck:
    def check(ok: bool, reason: str) -> ClearanceCheck:
        return ClearanceCheck(evidence.target_id, ok, reason, evidence.source_reference)

    if (not complete or evidence.assessed_at_s != now or contact is None
            or contact.observation.observed_at_s != now
            or contact.context.risk != RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK):
        return check(False, "fresh_independent_complete_clearance_evidence_required")
    role = next((a for a in plan.encounters.assessments
                 if a.target_id == evidence.target_id), None)
    normal = VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY
    if (setup.navigation_regime != NavigationRegime.INTERNATIONAL_OPEN_WATER
            or contact.context.regime != setup.navigation_regime
            or setup.visibility != Visibility.IN_SIGHT
            or contact.context.visibility != setup.visibility
            or setup.own_status != normal or contact.observation.status != normal
            or contact.observation.heading_rad is None or role is None
            or role.own_responsibility == Responsibility.UNRESOLVED
            or role.conservative_assumption):
        return check(False, "unsupported_or_unresolved_clearance_scope")
    base = next((c for c in plan.candidates if c.intent.hold_current), None)
    target_screen = None if base is None else next(
        (t for t in base.traffic if t.target_id == evidence.target_id), None
    )
    if (base is None or base.motion_gate.status != GateStatus.PASS
            or base.static_gate.status != GateStatus.PASS
            or target_screen is None or target_screen.status != CLEAR
            or contact.path.hull is None):
        return check(False, "clear_baseline_and_static_water_required")
    t = contact.observation
    dx, dy = t.position_m[0]-state.x_m, t.position_m[1]-state.y_m
    distance = hypot(dx, dy)
    own_v = _ground(state)
    required = (setup.domain.hull.bounding_radius_m+contact.path.hull.bounding_radius_m
                + config.clearance_margin_m)
    if distance <= required:
        return check(False, "clearance_distance_guard_not_met")
    opening = (dx*(t.ground_velocity_mps[0]-own_v[0])
               + dy*(t.ground_velocity_mps[1]-own_v[1]))/distance
    if opening < config.minimum_opening_speed_mps:
        return check(False, "opening_guard_not_met")
    latch = assessor.active_duty(setup.own_id, evidence.target_id)
    if latch is not None:
        # Overtaker must be ahead along the overtaken vessel's explicit bow,
        # in addition to independent confirmation and opening/clear baseline.
        own_overtakes = latch.overtaking_vessel_id == setup.own_id
        heading = t.heading_rad if own_overtakes else state.heading_rad
        if heading is None:
            return check(False, "overtaken_heading_unavailable")
        signed_advance = (-1 if own_overtakes else 1)*(dx*cos(heading)+dy*sin(heading))
        if signed_advance <= required:
            return check(False, "overtaker_not_demonstrably_ahead")
    return check(True, "external_confirmation_with_conditional_guards")


def _route_metrics(
    route: RouteReference, cumulative: Sequence[float], state: ShipState,
) -> tuple[RouteReference, float, float, float | None]:
    index, progress, _, error = project_onto_polyline(
        route.points_m, cumulative, (state.x_m, state.y_m),
        min_segment_index=route.start_segment_index,
    )
    a, b = route.points_m[index:index+2]
    course = atan2(b[1]-a[1], b[0]-a[0])
    vx, vy = _ground(state)
    course_error = None if hypot(vx, vy) <= 1e-9 else abs(
        wrap_angle_rad(atan2(vy, vx)-course)
    )
    return replace(route, start_segment_index=index), progress, error, course_error


def _min_relative_distance(a: Pair, b: Pair) -> float:
    dx, dy = b[0]-a[0], b[1]-a[1]
    den = dx*dx+dy*dy
    alpha = 0.0 if den == 0 else max(0.0, min(1.0, -(a[0]*dx+a[1]*dy)/den))
    return hypot(a[0]+alpha*dx, a[1]+alpha*dy)


def _lerp(a: Pair, b: Pair, f: float) -> Pair:
    return a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1])


def _truth_monitor(
    a: RolloutPoint, b: RolloutPoint, targets: Sequence[ScriptedVessel],
    contacts: tuple[PlanningContact, ...], step_index: int, setup: SimulationSetup,
    config: ClosedLoopConfig,
) -> tuple[float | None, float | None, MonitorEvent | None]:
    """Check proposed actual replay chord against independent target truth.

    Split every chord at target velocity switches. Use conservative circular
    hull envelopes (not exact polygons). Check target prediction-residual bound
    over each piece at its endpoints. No access by planner to these truth checks.
    """
    gap, max_error = None, None
    paths = {c.path.vessel_id: c.path for c in contacts}
    own0, own1 = (a.state.x_m, a.state.y_m), (b.state.x_m, b.state.y_m)
    dt = b.time_s-a.time_s
    for target in targets:
        path = paths.get(target.vessel_id)
        if path is None or len(path.states) <= step_index+1:
            return gap, max_error, MonitorEvent(b.time_s, "truth_contact_not_screened",
                                                target.vessel_id)
        p0, p1 = path.states[step_index:step_index+2]
        padding = (p0.position_padding_m(setup.screen_config.covariance_scale),
                   p1.position_padding_m(setup.screen_config.covariance_scale))
        if any(p is None for p in padding):
            return gap, max_error, MonitorEvent(b.time_s, "prediction_bound_unavailable",
                                                target.vessel_id)
        bound = max(padding)
        relative = []
        for t in target.split_times(a.time_s, b.time_s):
            fraction = (t-a.time_s)/dt
            truth = target.at(t)
            own_at = _lerp(own0, own1, fraction)
            predicted = _lerp(p0.position_m, p1.position_m, fraction)
            relative.append((truth.position_m[0]-own_at[0], truth.position_m[1]-own_at[1]))
            error = hypot(truth.position_m[0]-predicted[0], truth.position_m[1]-predicted[1])
            max_error = error if max_error is None else max(max_error, error)
            if error > bound+config.replay_numeric_tolerance:
                return gap, max_error, MonitorEvent(t, "target_prediction_bound_exceeded",
                                                    target.vessel_id, prediction_error_m=error)
            if p0.heading_rad is not None and p1.heading_rad is not None:
                expected = p0.heading_rad+fraction*wrap_angle_rad(p1.heading_rad-p0.heading_rad)
                if (p0.heading_error_bound_rad is not None
                        and p1.heading_error_bound_rad is not None):
                    heading_bound = max(p0.heading_error_bound_rad, p1.heading_error_bound_rad)
                    if truth.heading_rad is None or abs(
                        wrap_angle_rad(truth.heading_rad-expected)
                    ) > heading_bound+config.replay_numeric_tolerance:
                        return gap, max_error, MonitorEvent(t, "target_heading_bound_exceeded",
                                                            target.vessel_id)
        r = setup.domain.hull.bounding_radius_m+target.hull.bounding_radius_m
        distance_bound = min(_min_relative_distance(x, y)
                             for x, y in zip(relative, relative[1:]))-r
        gap = distance_bound if gap is None else min(gap, distance_bound)
        if distance_bound <= 0:
            return gap, max_error, MonitorEvent(b.time_s, "truth_circular_hull_not_separated",
                                                target.vessel_id, distance_bound)
    return gap, max_error, None


def _replay_matches(actual: ShipState, expected: ShipState, tolerance: float) -> bool:
    for name, value in actual.model_dump().items():
        delta = value-getattr(expected, name)
        if name == "heading_rad":
            delta = wrap_angle_rad(delta)
        if not isfinite(delta) or abs(delta) > tolerance:
            return False
    return True


def run_closed_loop(
    setup: SimulationSetup, config: ClosedLoopConfig, tracking: TrackingConfig,
    encounter: EncounterConfig, targets: Sequence[ScriptedVessel], sensor: Sensor,
    *, envelope: ManeuverEnvelope | None = None, rolling_response=None,
    require_seed_reserve: bool = True, follow_only: bool = False,
    hybrid_width_m: float | None = None, channel_nmpc: bool = False,
    long_preview: bool = False, adaptive_preview: bool = False, protection=None,
    recovery: rec.RecoveryPolicy | None = None, recovery_response=None,
    recovery_backup: bool = True,
) -> ClosedLoopResult:
    """Replan on fresh observations, execute only validated prefixes in simulator.

    The experiment halts on ambiguous/no-preference planning, missing tracks,
    replay discrepancy, or synthetic truth/residual monitor violation. A new
    candidate is always required; never reuse an expired previous trajectory.
    """
    if envelope is not None and config.prediction_model != MotionModel.CV:
        raise ValueError("independent branches require a CV baseline")
    targets = tuple(targets)
    ids = {t.vessel_id for t in targets}
    if len(ids) != len(targets) or setup.own_id in ids:
        raise ValueError("unique world vessel IDs required")
    if (max(config.execution_steps, config.recovery_execution_steps or 0)
            >= len(setup.rollout_config.offsets_s)-1
            or tracking.max_extrapolation_s < setup.rollout_config.horizon_s
            or any(t.legs[0].start_s > setup.now_s for t in targets)):
        raise ValueError("prefix must be strictly shorter than forecast and world must cover start")
    if follow_only and (rolling_response is None or not require_seed_reserve):
        raise ValueError("following requires servo replay and strict reserve")
    if hybrid_width_m is not None and (follow_only or rolling_response is None
            or not require_seed_reserve or envelope is None or not rolling_response.saturated
            or not 0 < hybrid_width_m < float("inf")):
        raise ValueError("hybrid requires positive width, strict reserve and saturated replay")
    if adaptive_preview and not long_preview:
        raise ValueError("adaptive preview requires long preview")
    if long_preview and (not channel_nmpc or setup.rollout_config.horizon_s != 100):
        raise ValueError("long preview requires 100 s channel NMPC")
    channel = None
    if channel_nmpc:
        from shipnav.local_planner.channel import Channel
        if hybrid_width_m is None:
            raise ValueError("channel NMPC requires hybrid width")
        channel = Channel.from_setup(setup, hybrid_width_m)
    if protection is not None:
        from shipnav.simulation.fallback import Protection, observation_fault
        if (not isinstance(protection, Protection) or channel is None or long_preview
                or len(targets) != 1 or setup.rollout_config.step_s != 1
                or setup.rollout_config.horizon_s != 100):
            raise ValueError("protection requires single-contact 100 s channel tracking")
    rolling = None
    if rolling_response is not None:
        from shipnav.simulation.rolling_traffic import RollingTraffic
        rolling = RollingTraffic(setup, rolling_response, channel=channel, protection=protection)
        rolling.long_preview = long_preview
        rolling.adaptive_preview = adaptive_preview
        rolling.require_seed_reserve = require_seed_reserve
        rolling.follow_only = follow_only
        rolling.hybrid_width_m = hybrid_width_m
    recovery_servo = None
    if recovery_response is not None:
        if (recovery is None or rolling is not None or envelope is None
                or len(targets) != 1 or config.recovery_execution_steps != 1):
            raise ValueError("recovery servo requires P7, one contact, envelope, one step")
        from shipnav.simulation.rolling_traffic import RollingTraffic
        recovery_servo = RollingTraffic(setup, recovery_response)
    tracker = TargetTracker(tracking)
    assessor = (EncounterAssessor(encounter) if config.continuation_policy is None else
                ContinuingEncounterAssessor(encounter, config.continuation_policy))
    model = create_dynamics_model(setup.profile)
    state, current, now = setup.initial.model_copy(deep=True), setup.current, setup.now_s
    route = setup.route
    cumulative = cumulative_route_lengths(route.points_m)
    route, progress, xte, course_error = _route_metrics(route, cumulative, state)
    phase, status, reason = Phase.TRACKING, SimulationStatus.BUDGET_COMPLETE, "cycle_budget"
    pending, ever_avoided = set(), False
    stable_rejoin = 0
    cycles = []
    executed = [RolloutPoint(now, state.model_copy(deep=True), _ground(state), current)]
    min_gap, max_xte = None, xte
    events = []
    revision = None
    last_replan = -float("inf")
    for _ in range(config.max_cycles):
        start = now
        snapshot = sensor(now, state.model_copy(deep=True), tuple(t.at(now) for t in targets))
        contacts, records, complete = _track_contacts(tracker, snapshot, setup, config, now, ids)
        fault = None
        if protection is not None:
            fault = observation_fault(rolling, contacts, complete)
            if fault:
                complete = False
        if recovery is not None:
            evidence = recovery.observe(now)
            if (not isinstance(evidence, rec.Evidence)
                    or not evidence.valid(now, recovery.revision())):
                status, reason = SimulationStatus.REVIEW_HALT, "missing_or_stale_evidence"
                events.append(rec.Event(now, "review", None, reason))
                break
            changed = revision is not None and revision != evidence.revision
            if changed and any(x < y for x, y in zip(evidence.revision, revision)):
                status, reason = SimulationStatus.REVIEW_HALT, "revision_rollback"
                events.append(rec.Event(now, "review", evidence.revision, reason))
                break
            revision = evidence.revision
            setup = replace(setup, water=evidence.water)
            live = replace(setup, initial=state, current=current, now_s=now, route=route)
            if not complete:
                events.append(rec.Event(now, "review", revision, fault or "incomplete_traffic"))
            elif changed or not rec.route_valid(live, evidence):
                trigger = "revision_changed" if changed else "remaining_route_invalid"
                replacement = None
                if now-last_replan >= recovery.cooldown_s and channel is None:
                    for option in rec.routes(live, recovery):
                        trial = replace(live, route=option)
                        if not rec.route_valid(trial, evidence):
                            continue
                        # No speculative encounter updates escape the trial.
                        trial_plan = _run_plan(trial, state, current, option, deepcopy(assessor),
                                               contacts, now, complete, config.joint_mode)
                        if envelope is not None:
                            trial_plan = select_independent(trial_plan, trial, contacts,
                                                            now, envelope)
                        preview = next((c for c in trial_plan.candidates
                                        if c.intent.candidate_id ==
                                        trial_plan.preferred_candidate_id), None)
                        if (trial_plan.status == PlanStatus.RANKED and preview is not None
                                and preview.status == CandidateStatus.ELIGIBLE
                                and rec.task_valid(trial, evidence, preview.rollout)):
                            replacement = option
                            break
                if replacement is None:
                    status, reason = SimulationStatus.REVIEW_HALT, "global_replan_failed"
                    if now-last_replan < recovery.cooldown_s:
                        reason = "replan_cooldown"
                    elif channel is not None:
                        reason = "channel_requires_rebuild"
                    events.append(rec.Event(now, "task_review", revision, reason))
                    break
                if not evidence.valid(now, recovery.revision()):
                    status, reason = SimulationStatus.REVIEW_HALT, "stale_plan"
                    events.append(rec.Event(now, "review", revision, reason))
                    break
                route = replacement
                cumulative = cumulative_route_lengths(route.points_m)
                route, progress, xte, course_error = _route_metrics(route, cumulative, state)
                stable_rejoin, last_replan = 0, now
                if ever_avoided:
                    phase = Phase.AVOIDING
                events.append(rec.Event(now, "global_replan", revision, trigger,
                                        route=route.points_m))
        plan = _run_plan(setup, state, current, route, assessor, contacts, now, complete,
                         config.joint_mode)
        lookup = {c.path.vessel_id: c for c in contacts}
        checks = []
        replan_after_release = False
        for proof in snapshot.clearance:
            checked = _clearance_guard(proof, lookup.get(proof.target_id), state, setup,
                                       config, assessor, plan, now, complete)
            if checked.accepted and envelope is not None and not hold_clear(
                plan, setup, lookup[proof.target_id], now, envelope
            ):
                checked = replace(checked, accepted=False, reason="alternative_hold_not_clear")
            checks.append(checked)
            active_episode = (isinstance(assessor, ContinuingEncounterAssessor)
                              and assessor.has_episode(setup.own_id, proof.target_id))
            if checked.accepted and (active_episode
                                     or assessor.active_duty(setup.own_id, proof.target_id)):
                assessor.confirm_past_and_clear(setup.own_id, proof.target_id,
                                                assessed_at_s=now)
                replan_after_release = True
        if replan_after_release:
            plan = _run_plan(setup, state, current, route, assessor, contacts, now, complete,
                         config.joint_mode)
        if envelope is not None:
            plan = select_independent(plan, setup, contacts, now, envelope)
        cleared = {c.target_id for c in checks if c.accepted}
        roles = {a.target_id: a for a in plan.encounters.assessments}
        for tid, a in roles.items():
            if a.own_responsibility not in (Responsibility.NONE, Responsibility.UNRESOLVED):
                pending.add(tid)
                ever_avoided = True
        for tid in tuple(pending):
            if (tid in cleared and tid in roles
                    and roles[tid].own_responsibility == Responsibility.NONE):
                pending.remove(tid)
        pending_without_duty = any(
            tid not in roles or roles[tid].own_responsibility == Responsibility.NONE
            for tid in pending
        )
        if pending:
            if recovery is not None and phase in (Phase.RECOVERING, Phase.REJOINED):
                events.append(rec.Event(now, "interrupt", revision, "renewed_duty"))
            phase = Phase.AVOIDING
            stable_rejoin = 0
        elif ever_avoided:
            if (phase != Phase.REJOINED or xte > config.rejoin_cross_track_m
                    or course_error is None or course_error > config.rejoin_course_error_rad):
                phase = Phase.RECOVERING
        chosen = next((c for c in plan.candidates
                       if c.intent.candidate_id == plan.preferred_candidate_id), None)
        event = None
        steps = 0
        cycle_gap, cycle_error = None, None
        if fault:
            status, reason = SimulationStatus.REVIEW_HALT, fault
        elif not complete or pending_without_duty or plan.status == PlanStatus.REVIEW:
            status, reason = SimulationStatus.REVIEW_HALT, "fresh_plan_or_clearance_requires_review"
        elif plan.status != PlanStatus.RANKED or chosen is None:
            status = SimulationStatus.NO_ELIGIBLE
            reason = (plan.reason if plan.reason == "no_robust_candidate"
                      else "no_fresh_preferred_candidate")
        elif chosen.status != CandidateStatus.ELIGIBLE:
            status, reason = SimulationStatus.REVIEW_HALT, "preferred_candidate_not_eligible"
        else:
            prefix = (config.recovery_execution_steps or config.execution_steps
                      if phase in (Phase.RECOVERING, Phase.REJOINED) else config.execution_steps)
            if protection is not None:
                prefix = 1
            if recovery_servo is not None:
                # Once active, retain the servo and its one-step limit on renewed risk.
                if phase in (Phase.RECOVERING, Phase.REJOINED):
                    rolling = recovery_servo
                if rolling is not None:
                    prefix = 1
            rollout = chosen.rollout
            if rolling is not None:
                try:
                    snapshot = replace(setup, initial=state, current=current,
                                       route=route, now_s=now)
                    try:
                        chosen, rollout, commands = rolling.track(
                            snapshot, plan, contacts, envelope, prefix)
                    except rec.NoVerifiedPreview:
                        if rolling is not recovery_servo or not recovery_backup:
                            raise
                        chosen, rollout, commands = rec.replay_backup(
                            rolling, snapshot, plan, contacts, envelope)
                except (ValueError, RuntimeError, ArithmeticError) as exc:
                    status, reason = SimulationStatus.REVIEW_HALT, str(exc)
                    chosen, prefix = None, 0
            if recovery is not None and prefix:
                live = replace(setup, initial=state, current=current, route=route, now_s=now)
                if not evidence.valid(now, recovery.revision()):
                    status, reason = SimulationStatus.REVIEW_HALT, "stale_plan"
                    events.append(rec.Event(now, "review", revision, reason))
                    prefix = 0
                elif phase in (Phase.RECOVERING, Phase.REJOINED):
                    decision = rec.Decision(
                        rec.clear(contacts, roles, ids, pending, complete),
                        rec.return_feasible(live, config, rollout, contacts, roles, envelope),
                        rec.route_valid(live, evidence), rec.task_valid(live, evidence, rollout),
                    )
                    if decision.allowed:
                        events.append(rec.Event(now, "recover", revision, "passed", decision))
                    else:
                        status = SimulationStatus.REVIEW_HALT
                        reason = "failed:" + ",".join(decision.failed)
                        action = "interrupt" if not decision.risk_clear else "task_review"
                        events.append(rec.Event(now, action, revision, reason, decision))
                        phase, stable_rejoin, prefix = Phase.SUSPENDED, 0, 0
                elif not rec.task_valid(live, evidence, rollout):
                    status, reason = SimulationStatus.REVIEW_HALT, "task_constraint_failed"
                    events.append(rec.Event(now, "task_review", revision, reason))
                    prefix = 0
                if not prefix:
                    chosen = None
            for i in range(prefix):
                previous = executed[-1]
                prediction = rollout[i+1]
                dt = prediction.time_s-now
                try:
                    if rolling is not None:
                        actual = rolling.replay(model, state, current, commands[i],
                                                prediction.actuators, setup.limits)
                    else:
                        actual = model.step(state.model_copy(deep=True),
                                            prediction.actuators.rudder_rad,
                                            prediction.actuators.shaft_rps, dt)
                    if dt <= 0 or not _replay_matches(actual, prediction.state,
                                                       config.replay_numeric_tolerance):
                        raise ValueError("replay discrepancy")
                    if _motion_reason(actual, prediction.actuators, setup.limits) is not None:
                        raise ValueError("executed state outside limits")
                except Exception as exc:
                    status = SimulationStatus.REPLAY_HALT
                    reason = f"mmg_replay:{type(exc).__name__}"
                    event = MonitorEvent(prediction.time_s, reason)
                    break
                proposed = RolloutPoint(prediction.time_s, actual.model_copy(deep=True),
                                        _ground(actual), prediction.actuators)
                actual_path = VesselPath(setup.own_id, now, setup.domain.hull, tuple(
                    DomainState.from_ship_state(
                        point.state, time_s=point.time_s,
                        ground_velocity_mps=point.ground_velocity_mps,
                        position_error_bound_m=setup.rollout_config.position_error_bound_m,
                        heading_error_bound_rad=setup.rollout_config.heading_error_bound_rad,
                    ) for point in (previous, proposed)
                ), setup.profile.profile_id)
                if _static_gate(actual_path, setup.domain, setup.water, setup.condition_id,
                                setup.screen_config).status != GateStatus.PASS:
                    status, reason = SimulationStatus.MONITOR_HALT, "actual_static_gate_failed"
                    event = MonitorEvent(prediction.time_s, reason)
                    break
                gap, err, event = _truth_monitor(previous, proposed, targets, contacts, i,
                                                setup, config)
                if event is not None:
                    status, reason = SimulationStatus.MONITOR_HALT, event.reason
                    break
                if isinstance(assessor, ContinuingEncounterAssessor):
                    observed_own = EncounterVessel(
                        setup.own_id, (actual.x_m, actual.y_m), _ground(actual),
                        actual.heading_rad, proposed.time_s, setup.own_status,
                    )
                    history_reason = assessor.committed_motion_reason(observed_own)
                    if history_reason is not None:
                        status, reason = SimulationStatus.MONITOR_HALT, history_reason
                        event = MonitorEvent(proposed.time_s, reason)
                        break
                if gap is not None:
                    cycle_gap = gap if cycle_gap is None else min(cycle_gap, gap)
                    min_gap = gap if min_gap is None else min(min_gap, gap)
                if err is not None:
                    cycle_error = err if cycle_error is None else max(cycle_error, err)
                if recovery is not None and revision != recovery.revision():
                    status, reason = SimulationStatus.REVIEW_HALT, "stale_plan"
                    events.append(rec.Event(now, "review", revision, reason))
                    break
                # Commit only simulated states that passed the monitor.
                executed.append(proposed)
                now, state, current = proposed.time_s, actual, proposed.actuators
                steps += 1
                if isinstance(assessor, ContinuingEncounterAssessor):
                    assessor.record_committed(observed_own)
                route, progress, xte, course_error = _route_metrics(route, cumulative, state)
                max_xte = max(max_xte, xte)
        if (status == SimulationStatus.BUDGET_COMPLETE
                and phase in (Phase.RECOVERING, Phase.REJOINED)):
            if (xte <= config.rejoin_cross_track_m and course_error is not None
                    and course_error <= config.rejoin_course_error_rad):
                stable_rejoin += 1
                if stable_rejoin >= config.rejoin_cycles:
                    phase = Phase.REJOINED
                    if config.stop_when_rejoined:
                        status = SimulationStatus.ROUTE_REJOINED
                        reason = "stable_simulated_route_rejoin"
            else:
                stable_rejoin = 0
                phase = Phase.RECOVERING
        if (recovery is not None and phase in (Phase.RECOVERING, Phase.REJOINED)
                and status not in (SimulationStatus.BUDGET_COMPLETE,
                                   SimulationStatus.ROUTE_REJOINED)):
            phase = Phase.SUSPENDED
            events.append(rec.Event(now, "interrupt", revision, reason))
        if (recovery is not None and status not in (
                SimulationStatus.BUDGET_COMPLETE, SimulationStatus.ROUTE_REJOINED)
                and (not events or events[-1].time_s < start
                     or events[-1].action in ("recover", "global_replan"))):
            events.append(rec.Event(now, "review", revision, reason))
        if protection is not None:
            if not rolling.log or rolling.log[-1]["time_s"] != start:
                rolling.log.append(dict(time_s=start, mode="review", rejected=[]))
            rolling.log[-1].update(committed_steps=steps, outcome=str(status), reason=reason)
        cycles.append(CycleRecord(
            start, now, phase, records, plan.status, plan.ranked_candidate_ids,
            None if chosen is None else chosen.intent.candidate_id,
            tuple((a.target_id, str(a.encounter), str(a.own_responsibility))
                  for a in plan.encounters.assessments),
            tuple(checks), tuple(sorted(pending)), steps, xte, progress, course_error,
            cycle_gap, cycle_error, event,
            tuple(EncounterCycleTrace(
                a.target_id, str(a.continuation.instantaneous_encounter),
                a.continuation.instantaneous_reason, a.continuation.acquired_at_s,
                a.continuation.retained, a.reason, a.continuation.reference_heading_rad,
                a.continuation.reference_course_rad, len(a.continuation.committed_motion),
            ) for a in plan.encounters.assessments if a.continuation is not None),
            plan.joint_resolution,
            () if chosen is None else tuple(
                (g.target_id, str(g.result.status), g.result.reason)
                for g in chosen.rule_gates
            ),
            () if chosen is None else tuple(
                (g.target_id, str(g.status)) for g in chosen.traffic
            ),
        ))
        if status != SimulationStatus.BUDGET_COMPLETE:
            break
    if (recovery is not None and phase in (Phase.RECOVERING, Phase.REJOINED)
            and status == SimulationStatus.REVIEW_HALT):
        phase = Phase.SUSPENDED
        events.append(rec.Event(now, "interrupt", revision, reason))
    return ClosedLoopResult(
        status, reason, phase, setup.profile.profile_id, tuple(cycles), tuple(executed),
        tuple(sorted(tid for tid in ids if assessor.active_duty(setup.own_id, tid) is not None)),
        tuple(sorted(pending)), min_gap, max_xte, xte, progress,
        tuple(recovery_servo.log) if recovery_servo is not None else (
            tuple(rolling.log) if rolling is not None else ()
        ), tuple(events),
    )

def run_recovery(*args, recovery: rec.RecoveryPolicy, **kwargs) -> ClosedLoopResult:
    """Strict P7 entry. Historical P5/P6 replay remains available separately."""
    if not isinstance(recovery, rec.RecoveryPolicy):
        raise ValueError("P7 requires explicit current evidence")
    return run_closed_loop(*args, recovery=recovery, **kwargs)
