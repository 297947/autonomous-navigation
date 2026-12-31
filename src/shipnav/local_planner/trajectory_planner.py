"""P5.4 offline finite candidate rollout, independent gates and diagnostic ranking.

Not NMPC, an operational controller, a COLREGs compliance certificate, or a
safety guarantee. All evidence, limits and numerical tolerances are scenario-
specific. Never execute a returned simulated actuator sequence on a vessel.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from enum import StrEnum
from math import atan2, cos, hypot, isclose, isfinite, pi, radians, sin
from typing import Any

from shipnav.global_planner.route_tracking import (
    cumulative_route_lengths,
    lookahead_target,
    project_onto_polyline,
    rate_limit,
    wrap_angle_rad,
)
from shipnav.local_planner.colregs import (
    EncounterAssessment,
    EncounterAssessor,
    EncounterContact,
    EncounterType,
    EncounterVessel,
    MultiEncounterAssessment,
    NavigationContext,
    NavigationRegime,
    Responsibility,
    RiskEvidence,
    StandOnDuty,
    VesselStatus,
    Visibility,
    risk_evidence_from_screen,
)
from shipnav.local_planner.dynamic_domain import (
    DomainScreen,
    DomainScreenConfig,
    DomainState,
    DynamicDomainProfile,
    Pair,
    VesselPath,
    screen_dynamic_domains,
)
from shipnav.local_planner.encounter_continuity import ContinuingEncounterAssessor
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.schemas.navigation import PathCandidate, ShipState
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.ship_model.vessel_profile import VesselProfile

CLEAR = ScreenStatus.NO_NOMINAL_CONFLICT


class GateStatus(StrEnum):
    PASS = "conditional_pass"
    BLOCK = "blocked"
    REVIEW = "review_required"


class CandidateStatus(StrEnum):
    ELIGIBLE = "conditionally_eligible_for_research_ranking"
    BLOCKED = "blocked"
    REVIEW = "review_required"
    ROLLOUT_FAILED = "rollout_failed"


class PlanStatus(StrEnum):
    RANKED = "conditional_research_preference"
    REVIEW = "external_review_required"
    NO_ELIGIBLE = "no_conditionally_eligible_candidate"


class JointPlanningMode(StrEnum):
    PAIRWISE_REVIEW = "pairwise_review"
    COMPATIBLE_GIVE_WAY = "compatible_give_way_research_intersection"


@dataclass(frozen=True)
class ResearchLimits:
    profile_id: str
    loading_id: str
    condition_id: str
    source_reference: str
    rudder_max_rad: float
    rudder_rate_radps: float
    shaft_min_rps: float
    shaft_max_rps: float
    shaft_rate_rps2: float
    ground_speed_min_mps: float
    ground_speed_max_mps: float
    max_abs_sway_mps: float
    max_abs_yaw_rate_radps: float

    def __post_init__(self) -> None:
        if not all(x.strip() for x in (
            self.profile_id, self.loading_id, self.condition_id, self.source_reference
        )):
            raise ValueError("profile/loading/condition/source required")
        if not all(isfinite(x) for x in (
            self.rudder_max_rad, self.rudder_rate_radps, self.shaft_min_rps,
            self.shaft_max_rps, self.shaft_rate_rps2, self.ground_speed_min_mps,
            self.ground_speed_max_mps, self.max_abs_sway_mps, self.max_abs_yaw_rate_radps,
        )):
            raise ValueError("nonfinite scenario limits")
        if (not 0 < self.rudder_max_rad < pi/2 or self.rudder_rate_radps <= 0
                or not 0 <= self.shaft_min_rps < self.shaft_max_rps
                or self.shaft_rate_rps2 <= 0
                or not 0 <= self.ground_speed_min_mps < self.ground_speed_max_mps
                or min(self.max_abs_sway_mps, self.max_abs_yaw_rate_radps) <= 0):
            raise ValueError("invalid forward-only scenario limits")


@dataclass(frozen=True)
class Actuators:
    rudder_rad: float
    shaft_rps: float

    def __post_init__(self) -> None:
        if not isfinite(self.rudder_rad) or not isfinite(self.shaft_rps):
            raise ValueError("finite actuator state required")


@dataclass(frozen=True)
class RouteReference:
    points_m: tuple[Pair, ...]
    start_segment_index: int = 0

    def __post_init__(self) -> None:
        if any(len(p) != 2 for p in self.points_m):
            raise ValueError("route points must be ENU pairs")
        points = tuple((float(p[0]), float(p[1])) for p in self.points_m)
        cumulative_route_lengths(points)
        if not 0 <= self.start_segment_index < len(points)-1:
            raise ValueError("initial segment index outside reference route")
        object.__setattr__(self, "points_m", points)

    @classmethod
    def from_path_candidate(cls, path: PathCandidate, *, start_segment_index: int = 0):
        return cls(tuple((p.x_m, p.y_m) for p in path.waypoints), start_segment_index)


@dataclass(frozen=True)
class RolloutConfig:
    horizon_s: float
    step_s: float
    avoidance_hold_s: float
    lookahead_m: float
    heading_kp: float
    yaw_rate_kd: float
    heading_offsets_rad: tuple[float, ...]
    shaft_factors: tuple[float, ...]
    position_error_bound_m: float | None
    heading_error_bound_rad: float | None
    max_steps: int
    max_candidates: int

    def __post_init__(self) -> None:
        if not all(isfinite(x) for x in (
            self.horizon_s, self.step_s, self.avoidance_hold_s, self.lookahead_m,
            self.heading_kp, self.yaw_rate_kd,
        )):
            raise ValueError("finite rollout settings required")
        if (min(self.horizon_s, self.step_s, self.lookahead_m, self.heading_kp) <= 0
                or not 0 < self.avoidance_hold_s <= self.horizon_s or self.yaw_rate_kd < 0
                or type(self.max_steps) is not int or self.max_steps < 1
                or type(self.max_candidates) is not int or self.max_candidates < 2):
            raise ValueError("invalid rollout settings")
        count = self.horizon_s/self.step_s
        if not isfinite(count) or not isclose(count, round(count), rel_tol=0, abs_tol=1e-9):
            raise ValueError("horizon must be an integer number of integration steps")
        if count > self.max_steps:
            raise ValueError("rollout step budget exceeded")
        for field in ("heading_offsets_rad", "shaft_factors"):
            values = tuple(getattr(self, field))
            if not values or len(set(values)) != len(values) or not all(
                isfinite(x) for x in values
            ):
                raise ValueError("candidate lattice numbers must be finite and unique")
            object.__setattr__(self, field, values)
        if (0 not in self.heading_offsets_rad or 1 not in self.shaft_factors
                or any(abs(x) >= pi/2 for x in self.heading_offsets_rad)
                or any(not 0 < x <= 1 for x in self.shaft_factors)
                or 1+len(self.heading_offsets_rad)*len(self.shaft_factors) > self.max_candidates):
            raise ValueError("candidate lattice requires nominal and bounded forward-only inputs")
        for v, upper in ((self.position_error_bound_m, float("inf")),
                         (self.heading_error_bound_rad, pi)):
            if v is not None and (not isfinite(v) or not 0 <= v <= upper):
                raise ValueError("invalid explicit own prediction-error bound")

    @property
    def offsets_s(self) -> tuple[float, ...]:
        return tuple(i*self.step_s for i in range(round(self.horizon_s/self.step_s)+1))


@dataclass(frozen=True)
class RuleProxyConfig:
    action_window_s: float
    min_course_change_rad: float
    min_speed_reduction_mps: float
    initial_stand_on_course_tolerance_rad: float
    initial_stand_on_speed_tolerance_mps: float
    min_course_speed_mps: float
    crossing_track_tolerance_m: float
    crossing_course_tolerance_rad: float
    crossing_astern_margin_m: float

    def __post_init__(self) -> None:
        if not all(isfinite(x) and x > 0 for x in self.__dict__.values()):
            raise ValueError("positive finite rule-proxy thresholds required")
        if (self.min_course_change_rad >= pi/2
                or self.initial_stand_on_course_tolerance_rad >= self.min_course_change_rad
                or self.crossing_course_tolerance_rad >= pi/4):
            raise ValueError("invalid angle tolerances")
        # None of these thresholds is a statutory definition of ample time,
        # substantial alteration, stand-on tolerance or safe passing distance.


@dataclass(frozen=True)
class RankingWeights:
    distance_scale_m: float
    mean_cross_track: float
    terminal_cross_track: float
    progress_deficit: float
    rudder_effort: float
    shaft_deviation: float
    conditional_clearance: float

    def __post_init__(self) -> None:
        if (not all(isfinite(x) and x >= 0 for x in self.__dict__.values())
                or self.distance_scale_m <= 0):
            raise ValueError("finite nonnegative weights and positive scale required")
        if not any((self.mean_cross_track, self.terminal_cross_track, self.progress_deficit,
                    self.rudder_effort, self.shaft_deviation, self.conditional_clearance)):
            raise ValueError("some nonzero ranking weight required")


@dataclass(frozen=True)
class StraightCorridor:
    """Finite ENU centreline with independent left/right widths in metres."""

    start_m: Pair
    end_m: Pair
    left_m: float
    right_m: float

    def __post_init__(self) -> None:
        for name in ("start_m", "end_m"):
            point = tuple(getattr(self, name))
            if len(point) != 2 or not all(isfinite(x) for x in point):
                raise ValueError("finite ENU endpoints required")
            object.__setattr__(self, name, point)
        if not all(isfinite(x) and x > 0 for x in (self.left_m, self.right_m, self.length_m)):
            raise ValueError("positive finite corridor length and widths required")

    @property
    def length_m(self) -> float:
        return hypot(self.end_m[0]-self.start_m[0], self.end_m[1]-self.start_m[1])

    def margin_m(self, points: Sequence[Pair], radius_m: float) -> float:
        """Minimum signed clearance to either bank or end cap after padding."""
        if not points or not isfinite(radius_m) or radius_m < 0:
            raise ValueError("nonempty path and finite nonnegative padding required")
        length = self.length_m
        ux = (self.end_m[0]-self.start_m[0])/length
        uy = (self.end_m[1]-self.start_m[1])/length
        margin = float("inf")
        for x, y in points:
            dx, dy = x-self.start_m[0], y-self.start_m[1]
            along, left = ux*dx+uy*dy, ux*dy-uy*dx
            if not isfinite(along) or not isfinite(left):
                raise ValueError("invalid corridor projection")
            margin = min(margin, along, length-along, self.left_m-left, self.right_m+left)
        return margin-radius_m


@dataclass(frozen=True)
class StaticWater:
    """Explicit profile/condition-bound *scenario* chart coverage.

    Exactly one representation: raw rectangular water extent, or supplied
    already-margined polygon (e.g. P4 chart centre geometry). The declared
    buffer must cover hull+position uncertainty+extra clearance. No depth,
    tide, chart completeness or actual buffer construction is inferred.
    """

    profile_id: str
    loading_id: str
    condition_id: str
    source_reference: str
    additional_clearance_m: float
    raw_box_m: tuple[float, float, float, float] | None = None
    buffered_geometry: Any = None
    declared_buffer_m: float | None = None
    corridor: StraightCorridor | None = None

    def __post_init__(self) -> None:
        if not all(s.strip() for s in (
            self.profile_id, self.loading_id, self.condition_id, self.source_reference
        )):
            raise ValueError("explicit chart scope and source required")
        if not isfinite(self.additional_clearance_m) or self.additional_clearance_m < 0:
            raise ValueError("nonnegative chart clearance required")
        if (self.raw_box_m is None) == (self.buffered_geometry is None):
            raise ValueError("choose exactly raw fixture box or prebuffered chart geometry")
        if self.raw_box_m is not None:
            if len(self.raw_box_m) != 4 or not all(isfinite(x) for x in self.raw_box_m):
                raise ValueError("finite water box bounds required")
            xmin, ymin, xmax, ymax = self.raw_box_m
            if xmin >= xmax or ymin >= ymax or self.declared_buffer_m is not None:
                raise ValueError("invalid raw water box")
        elif (self.declared_buffer_m is None or not isfinite(self.declared_buffer_m)
              or self.declared_buffer_m < 0):
            raise ValueError("explicit supplied chart buffer required")


@dataclass(frozen=True)
class PlanningContact:
    observation: EncounterVessel
    path: VesselPath
    context: NavigationContext

    def __post_init__(self) -> None:
        if self.observation.vessel_id != self.path.vessel_id:
            raise ValueError("observation/prediction identity mismatch")
        if (self.path.observed_at_s is not None
                and self.path.observed_at_s != self.observation.observed_at_s):
            raise ValueError("observation/prediction timestamp mismatch")


@dataclass(frozen=True)
class CandidateIntent:
    candidate_id: str
    hold_current: bool
    heading_offset_rad: float
    shaft_factor: float
    reference_heading_rad: float | None = None


@dataclass(frozen=True)
class RolloutPoint:
    time_s: float
    state: ShipState
    ground_velocity_mps: Pair
    actuators: Actuators


@dataclass(frozen=True)
class GateResult:
    status: GateStatus
    reason: str


@dataclass(frozen=True)
class RuleGate:
    target_id: str
    result: GateResult


@dataclass(frozen=True)
class RankingMetrics:
    mean_cross_track_m: float
    terminal_cross_track_m: float
    progress_m: float
    progress_deficit_m: float
    mean_rudder_fraction: float
    mean_shaft_deviation_fraction: float
    minimum_screen_axis_gap_bound_m: float | None
    score: float


@dataclass(frozen=True)
class CandidateEvaluation:
    intent: CandidateIntent
    status: CandidateStatus
    reason: str
    rollout: tuple[RolloutPoint, ...]
    motion_gate: GateResult
    static_gate: GateResult
    traffic: tuple[DomainScreen, ...]
    rule_gates: tuple[RuleGate, ...]
    metrics: RankingMetrics | None = None


@dataclass(frozen=True)
class LocalPlan:
    status: PlanStatus
    reason: str
    encounters: MultiEncounterAssessment
    candidates: tuple[CandidateEvaluation, ...]
    ranked_candidate_ids: tuple[str, ...]
    preferred_candidate_id: str | None
    profile_id: str
    condition_id: str
    joint_resolution: str = "pairwise_review_default"


def _ground(state: ShipState) -> Pair:
    """Explicit zero-current scenario only; no wind/current backend assumption."""
    c, s = cos(state.heading_rad), sin(state.heading_rad)
    return (c*state.surge_mps-s*state.sway_mps, s*state.surge_mps+c*state.sway_mps)


def _motion_reason(state: ShipState, u: Actuators, limits: ResearchLimits) -> str | None:
    if not all(isfinite(v) for v in state.model_dump().values()):
        return "nonfinite_mmg_state"
    speed = hypot(state.surge_mps, state.sway_mps)
    if (state.surge_mps < 0 or not limits.ground_speed_min_mps <= speed
            <= limits.ground_speed_max_mps or abs(state.sway_mps) > limits.max_abs_sway_mps
            or abs(state.yaw_rate_radps) > limits.max_abs_yaw_rate_radps):
        return "state_outside_explicit_motion_limits"
    if (abs(u.rudder_rad) > limits.rudder_max_rad
            or not limits.shaft_min_rps <= u.shaft_rps <= limits.shaft_max_rps):
        return "actuator_outside_explicit_limits"
    return None


def _intents(
    config: RolloutConfig, reference_heading_rad: float | None = None,
) -> tuple[CandidateIntent, ...]:
    return (CandidateIntent("hold", True, 0, 1),) + tuple(
        CandidateIntent(f"route_{i:02d}_{j:02d}", False, angle, shaft, reference_heading_rad)
        for i, angle in enumerate(config.heading_offsets_rad)
        for j, shaft in enumerate(config.shaft_factors)
    )


def _rollout(
    intent: CandidateIntent, profile: VesselProfile, initial: ShipState, current: Actuators,
    route: RouteReference, limits: ResearchLimits, config: RolloutConfig, now_s: float,
) -> tuple[tuple[RolloutPoint, ...], GateResult]:
    """Every candidate gets a new backend; controls use sampled rate limiting."""
    assert profile.nominal_shaft_rate_rps is not None
    nominal = profile.nominal_shaft_rate_rps
    shaft_target = current.shaft_rps if intent.hold_current else nominal*intent.shaft_factor
    if not limits.shaft_min_rps <= shaft_target <= limits.shaft_max_rps:
        return (), GateResult(GateStatus.BLOCK, "candidate_shaft_target_outside_limits")
    reason = _motion_reason(initial, current, limits)
    if reason is not None:
        return (), GateResult(GateStatus.BLOCK, reason)
    cumulative = cumulative_route_lengths(route.points_m)
    state = initial.model_copy(deep=True)
    actuators = current
    samples = [RolloutPoint(now_s, state.model_copy(deep=True), _ground(state), current)]
    index = route.start_segment_index
    try:
        model = create_dynamics_model(profile)
        for i, offset in enumerate(config.offsets_s[:-1]):
            if intent.hold_current:
                heading_ref = initial.heading_rad
            elif intent.heading_offset_rad != 0 and offset < config.avoidance_hold_s:
                anchor = (initial.heading_rad if intent.reference_heading_rad is None
                          else intent.reference_heading_rad)
                heading_ref = anchor + intent.heading_offset_rad
            else:
                goal, index, _, _ = lookahead_target(
                    route.points_m, cumulative, (state.x_m, state.y_m), config.lookahead_m,
                    min_segment_index=index,
                )
                dx, dy = goal[0]-state.x_m, goal[1]-state.y_m
                heading_ref = state.heading_rad if hypot(dx, dy) <= 1e-9 else atan2(dy, dx)
            target_rudder = (config.heading_kp*wrap_angle_rad(heading_ref-state.heading_rad)
                             - config.yaw_rate_kd*state.yaw_rate_radps)
            target_rudder = max(-limits.rudder_max_rad, min(limits.rudder_max_rad, target_rudder))
            nxt = Actuators(
                rate_limit(actuators.rudder_rad, target_rudder,
                           limits.rudder_rate_radps, config.step_s),
                rate_limit(actuators.shaft_rps, shaft_target,
                           limits.shaft_rate_rps2, config.step_s),
            )
            # Held sample command; rate bound is at control updates, not a
            # continuous actuator servo model. Independent validation follows.
            state = model.step(state, nxt.rudder_rad, nxt.shaft_rps, config.step_s)
            reason = _motion_reason(state, nxt, limits)
            if reason is not None:
                return tuple(samples), GateResult(GateStatus.BLOCK, reason)
            samples.append(RolloutPoint(now_s+config.offsets_s[i+1], state.model_copy(deep=True),
                                        _ground(state), nxt))
            actuators = nxt
    except Exception as exc:
        # Backends may reject their validity domains or optional dependencies.
        return tuple(samples), GateResult(
            GateStatus.REVIEW, f"backend_rollout_failed:{type(exc).__name__}"
        )
    return tuple(samples), GateResult(GateStatus.PASS, "complete_mmg_rollout")


def _validate_rollout(
    rollout: tuple[RolloutPoint, ...], initial: ShipState, current: Actuators,
    limits: ResearchLimits, config: RolloutConfig, domain: DynamicDomainProfile,
    condition_id: str, now_s: float,
) -> GateResult:
    """Recheck stored poses, timestamps, actuator samples, and chord-speed scope."""
    offsets = config.offsets_s
    if len(rollout) != len(offsets):
        return GateResult(GateStatus.REVIEW, "incomplete_rollout")
    if rollout[0].state != initial or rollout[0].actuators != current:
        return GateResult(GateStatus.BLOCK, "initial_state_inconsistent")
    for i, (p, t) in enumerate(zip(rollout, offsets)):
        if p.time_s != now_s+t or p.ground_velocity_mps != _ground(p.state):
            return GateResult(GateStatus.BLOCK, "invalid_rollout_grid_or_ground_velocity")
        reason = _motion_reason(p.state, p.actuators, limits)
        if reason is not None:
            return GateResult(GateStatus.BLOCK, reason)
        speed = hypot(*p.ground_velocity_mps)
        if i:
            prev = rollout[i-1]
            dt = p.time_s-prev.time_s
            if dt <= 0:
                return GateResult(GateStatus.BLOCK, "nonincreasing_rollout_timestamps")
            if (abs(p.actuators.rudder_rad-prev.actuators.rudder_rad)
                    > limits.rudder_rate_radps*dt+1e-9
                    or abs(p.actuators.shaft_rps-prev.actuators.shaft_rps)
                    > limits.shaft_rate_rps2*dt+1e-9):
                return GateResult(GateStatus.BLOCK, "sampled_actuator_rate_violation")
            chord_speed = hypot(p.state.x_m-prev.state.x_m, p.state.y_m-prev.state.y_m)/dt
            if chord_speed > limits.ground_speed_max_mps+1e-9:
                return GateResult(GateStatus.BLOCK, "chord_speed_outside_motion_limits")
            speed = max(speed, chord_speed)
        try:
            domain.extents(speed, condition_id=condition_id)
        except (OverflowError, ValueError):
            return GateResult(GateStatus.REVIEW, "own_domain_outside_scenario")
    return GateResult(GateStatus.PASS, "stored_rollout_constraints_checked")


def _vessel_path(
    rollout: tuple[RolloutPoint, ...], vessel_id: str, domain: DynamicDomainProfile,
    config: RolloutConfig, now_s: float,
) -> VesselPath:
    return VesselPath(vessel_id, now_s, domain.hull, tuple(
        DomainState.from_ship_state(
            p.state, time_s=p.time_s, ground_velocity_mps=p.ground_velocity_mps,
            position_error_bound_m=config.position_error_bound_m,
            heading_error_bound_rad=config.heading_error_bound_rad,
        ) for p in rollout
    ), domain.profile_id, covariance_scope="explicit_scenario_bounds")


def _static_gate(
    path: VesselPath, domain: DynamicDomainProfile, water: StaticWater | None, condition_id: str,
    screen_config: DomainScreenConfig,
) -> GateResult:
    if water is None:
        return GateResult(GateStatus.REVIEW, "no_static_water_evidence")
    if ((water.profile_id, water.loading_id, water.condition_id)
            != (domain.profile_id, domain.geometry.loading_id, condition_id)):
        return GateResult(GateStatus.REVIEW, "static_water_profile_or_condition_mismatch")
    padding = tuple(p.position_padding_m(screen_config.covariance_scale) for p in path.states)
    if any(p is None for p in padding):
        return GateResult(GateStatus.REVIEW, "missing_own_position_error_bound")
    radius = domain.hull.bounding_radius_m+water.additional_clearance_m+max(padding)
    if not isfinite(radius):
        return GateResult(GateStatus.REVIEW, "invalid_static_padding")
    points = tuple(p.position_m for p in path.states)
    # An optional corridor further constrains either source of chart coverage.
    # Its padded interior is convex, so endpoint checks cover each linear chord.
    if water.corridor is not None:
        try:
            margin = water.corridor.margin_m(points, radius)
        except ValueError:
            return GateResult(GateStatus.REVIEW, "invalid_corridor_projection")
        if margin <= 0:
            return GateResult(GateStatus.BLOCK, "padded_hull_outside_corridor")
    if water.raw_box_m is not None:
        xmin, ymin, xmax, ymax = water.raw_box_m
        # Convex shrunken box contains every centre chord if endpoints inside.
        if all(xmin+radius < x < xmax-radius and ymin+radius < y < ymax-radius
               for x, y in points):
            return GateResult(GateStatus.PASS, "conditional_raw_box_chord_coverage")
        return GateResult(GateStatus.BLOCK, "hull_padding_outside_raw_water_box")
    if water.declared_buffer_m is None or water.declared_buffer_m < radius:
        return GateResult(GateStatus.REVIEW, "supplied_chart_buffer_insufficient")
    try:
        from shapely.geometry import LineString

        geom = water.buffered_geometry
        if geom.geom_type not in ("Polygon", "MultiPolygon") or geom.is_empty or not geom.is_valid:
            return GateResult(GateStatus.REVIEW, "invalid_chart_geometry")
        line = LineString(points)
        if line.length == 0:
            from shapely.geometry import Point

            line = Point(points[0])
        if geom.covers(line) and geom.boundary.distance(line) > 0:
            return GateResult(GateStatus.PASS, "conditional_buffered_chart_chord_coverage")
        return GateResult(GateStatus.BLOCK, "centre_chord_outside_buffered_chart")
    except Exception:
        return GateResult(GateStatus.REVIEW, "chart_geometry_check_unavailable")


def _course_changes(
    rollout: tuple[RolloutPoint, ...], cfg: RuleProxyConfig,
) -> tuple[tuple[float, ...], tuple[float, ...]] | None:
    speeds = tuple(hypot(*p.ground_velocity_mps) for p in rollout)
    if min(speeds) < cfg.min_course_speed_mps:
        return None
    courses = tuple(atan2(p.ground_velocity_mps[1], p.ground_velocity_mps[0]) for p in rollout)
    changes = [0.0]
    for a, b in zip(courses, courses[1:]):
        changes.append(changes[-1]+wrap_angle_rad(b-a))
    return tuple(changes), speeds


def _crossing_proxy(
    rollout: tuple[RolloutPoint, ...], target: VesselPath, cfg: RuleProxyConfig,
) -> GateResult:
    """Approximate crossing of the target's moving straight ground-track line."""
    if (not target.states or len(target.states) != len(rollout)
            or any(a.time_s != b.time_s for a, b in zip(rollout, target.states))):
        return GateResult(GateStatus.REVIEW, "crossing_target_grid_unavailable")
    first = target.states[0]
    speed = hypot(*first.ground_velocity_mps)
    if speed < cfg.min_course_speed_mps:
        return GateResult(GateStatus.REVIEW, "crossing_target_course_unavailable")
    fx, fy = (v/speed for v in first.ground_velocity_mps)
    px, py = -fy, fx
    base = atan2(fy, fx)
    coordinates = []
    previous_progress = -float("inf")
    for a, b in zip(rollout, target.states):
        vx, vy = b.ground_velocity_mps
        dx, dy = b.position_m[0]-first.position_m[0], b.position_m[1]-first.position_m[1]
        progress = dx*fx+dy*fy
        if (hypot(vx, vy) < cfg.min_course_speed_mps
                or abs(wrap_angle_rad(atan2(vy, vx)-base)) > cfg.crossing_course_tolerance_rad
                or abs(dx*px+dy*py) > cfg.crossing_track_tolerance_m
                or progress+cfg.crossing_track_tolerance_m < previous_progress):
            return GateResult(GateStatus.REVIEW, "crossing_proxy_requires_straight_target_track")
        previous_progress = max(previous_progress, progress)
        rx, ry = a.state.x_m-b.position_m[0], a.state.y_m-b.position_m[1]
        coordinates.append((rx*fx+ry*fy, rx*px+ry*py))
    crossings = 0
    for (x0, y0), (x1, y1) in zip(coordinates, coordinates[1:]):
        if y0*y1 > 0:
            continue
        if abs(y1-y0) <= 1e-12:
            if abs(y0) <= 1e-12:
                return GateResult(GateStatus.REVIEW, "crossing_proxy_collinear_relative_track")
            continue
        alpha = -y0/(y1-y0)
        if 0 <= alpha <= 1:
            crossings += 1
            longitudinal = x0+alpha*(x1-x0)
            if longitudinal >= -cfg.crossing_astern_margin_m:
                return GateResult(GateStatus.BLOCK, "crossing_ahead_or_near_target_track_proxy")
    return GateResult(GateStatus.PASS, "crossing_astern_proxy" if crossings else
                      "no_crossing_apparent_within_horizon")


def _rule_gate(
    assessment: EncounterAssessment, rollout: tuple[RolloutPoint, ...],
    target: VesselPath, cfg: RuleProxyConfig,
) -> RuleGate:
    def result(status: GateStatus, reason: str) -> RuleGate:
        return RuleGate(assessment.target_id, GateResult(status, reason))

    if assessment.review_required or assessment.own_responsibility == Responsibility.UNRESOLVED:
        return result(GateStatus.REVIEW, "encounter_requires_external_review")
    if assessment.own_responsibility == Responsibility.NONE:
        return result(GateStatus.PASS, "independently_assessed_no_risk_label")
    if assessment.own_responsibility == Responsibility.STAND_ON:
        if assessment.stand_on_duty != StandOnDuty.INITIALLY_KEEP_COURSE_SPEED:
            return result(GateStatus.REVIEW, "stand_on_escalation_not_implemented")
    motion = _course_changes(rollout, cfg)
    if motion is None:
        return result(GateStatus.REVIEW, "actual_ground_course_not_established")
    changes, speeds = motion
    reference = assessment.continuation
    if reference is not None:
        # Measure action once from the episode anchor, not once per replan.
        # Only committed samples count as past action; forecast is fresh.
        current_course = atan2(rollout[0].ground_velocity_mps[1],
                               rollout[0].ground_velocity_mps[0])
        delta = wrap_angle_rad(current_course-reference.reference_course_rad)
        past = tuple((m.time_s, wrap_angle_rad(m.course_rad-reference.reference_course_rad),
                      m.speed_mps) for m in reference.committed_motion[:-1])
        future = tuple((p.time_s, delta+c, speed)
                       for p, c, speed in zip(rollout, changes, speeds))
        combined = past+future
        if any(abs(c) > reference.max_own_course_change_rad for _, c, _ in combined):
            return result(GateStatus.BLOCK, "episode_course_bound_exceeded")
        early_ref = tuple((c, speed) for t, c, speed in combined
                          if t <= reference.acquired_at_s+cfg.action_window_s+1e-9)
        if assessment.own_responsibility == Responsibility.MUTUAL_HEAD_ON:
            reached = False
            for c, _ in early_ref:
                if c > cfg.initial_stand_on_course_tolerance_rad:
                    return result(GateStatus.BLOCK, "episode_early_port_change")
                if c <= -cfg.min_course_change_rad:
                    reached = True
                    break
            if not reached:
                return result(GateStatus.BLOCK, "episode_action_deadline_not_met")
            # Do not repeatedly turn further right, nor undo the demonstrated
            # turn before external clearance. All other candidate gates remain.
            achieved = False
            for _, c, _ in combined:
                if c <= -cfg.min_course_change_rad:
                    achieved = True
                if achieved and c > -(cfg.min_course_change_rad
                                      - cfg.initial_stand_on_course_tolerance_rad):
                    return result(GateStatus.BLOCK, "episode_starboard_action_undone")
            return result(GateStatus.PASS, "episode_starboard_action_proxy")
        if assessment.own_responsibility == Responsibility.STAND_ON:
            if any(abs(c) > cfg.initial_stand_on_course_tolerance_rad
                   or abs(speed-reference.reference_speed_mps)
                   > cfg.initial_stand_on_speed_tolerance_mps for _, c, speed in combined):
                return result(GateStatus.BLOCK, "episode_stand_on_course_speed_changed")
            return result(GateStatus.PASS, "episode_stand_on_course_speed_proxy")
        if assessment.encounter == EncounterType.CROSSING_GIVE_WAY:
            if not any(abs(c) >= cfg.min_course_change_rad
                       or reference.reference_speed_mps-speed >= cfg.min_speed_reduction_mps
                       for c, speed in early_ref):
                return result(GateStatus.BLOCK, "episode_give_way_deadline_not_met")
            return RuleGate(assessment.target_id, _crossing_proxy(rollout, target, cfg))
        if (assessment.encounter == EncounterType.OVERTAKING
                and assessment.own_responsibility == Responsibility.GIVE_WAY):
            return result(GateStatus.PASS, "episode_overtaking_keep_clear_duty_retained")
        return result(GateStatus.REVIEW, "unsupported_episode_responsibility")
    early = tuple(i for i, p in enumerate(rollout)
                  if p.time_s-rollout[0].time_s <= cfg.action_window_s+1e-9)
    if assessment.own_responsibility == Responsibility.MUTUAL_HEAD_ON:
        reached = False
        for i in early:
            if changes[i] > cfg.initial_stand_on_course_tolerance_rad:
                return result(GateStatus.BLOCK, "initial_port_course_change_head_on_proxy")
            if changes[i] <= -cfg.min_course_change_rad:
                reached = True
                break
        if not reached:
            return result(GateStatus.BLOCK, "early_starboard_course_change_not_demonstrated")
        return result(GateStatus.PASS, "early_starboard_course_change_proxy")
    if assessment.own_responsibility == Responsibility.STAND_ON:
        if (max(abs(c) for c in changes) > cfg.initial_stand_on_course_tolerance_rad
                or max(abs(s-speeds[0]) for s in speeds)
                > cfg.initial_stand_on_speed_tolerance_mps):
            return result(GateStatus.BLOCK, "initial_stand_on_course_speed_proxy")
        return result(GateStatus.PASS, "initial_stand_on_course_speed_maintained_proxy")
    if assessment.own_responsibility == Responsibility.GIVE_WAY:
        if assessment.encounter == EncounterType.CROSSING_GIVE_WAY:
            if not any(abs(changes[i]) >= cfg.min_course_change_rad
                       or speeds[0]-speeds[i] >= cfg.min_speed_reduction_mps for i in early):
                return result(GateStatus.BLOCK, "early_give_way_change_not_demonstrated")
            return RuleGate(assessment.target_id, _crossing_proxy(rollout, target, cfg))
        if assessment.encounter == EncounterType.OVERTAKING:
            return result(GateStatus.PASS, "overtaking_duty_retained_no_release_in_planner")
    return result(GateStatus.REVIEW, "unsupported_rule_responsibility")


def _combined_risk(provided: RiskEvidence, screen: DomainScreen | None) -> RiskEvidence:
    if provided == RiskEvidence.POTENTIAL:
        return provided
    screen_risk = RiskEvidence.DOUBT if screen is None else risk_evidence_from_screen(screen.status)
    if screen_risk in (RiskEvidence.POTENTIAL, RiskEvidence.DOUBT):
        return screen_risk
    # Never manufacture no-risk from geometry. Preserve external evidence only
    # when the conditional baseline has no contradictory screen result.
    return provided


def _metrics(
    rollout: tuple[RolloutPoint, ...], route: RouteReference, profile: VesselProfile,
    limits: ResearchLimits, config: RolloutConfig, weights: RankingWeights,
    traffic: tuple[DomainScreen, ...],
) -> RankingMetrics:
    cum = cumulative_route_lengths(route.points_m)
    index = route.start_segment_index
    progresses, cross_tracks = [], []
    for p in rollout:
        index, progress, _, error = project_onto_polyline(
            route.points_m, cum, (p.state.x_m, p.state.y_m), min_segment_index=index,
        )
        progresses.append(progress)
        cross_tracks.append(error)
    assert profile.nominal_speed_mps is not None and profile.nominal_shaft_rate_rps is not None
    achieved = progresses[-1]-progresses[0]
    desired = min(config.horizon_s*profile.nominal_speed_mps, cum[-1]-progresses[0])
    deficit = max(0, desired-achieved)
    n = len(rollout)
    rudder = sum(abs(p.actuators.rudder_rad)/limits.rudder_max_rad for p in rollout)/n
    shaft = sum(abs(p.actuators.shaft_rps-profile.nominal_shaft_rate_rps)/
                profile.nominal_shaft_rate_rps for p in rollout)/n
    mean = sum(cross_tracks)/n
    gaps = [t.expanded_own_domain.minimum_axis_gap_bound_m for t in traffic]
    gap = min(gaps) if gaps and all(g is not None for g in gaps) else None
    scale = weights.distance_scale_m
    score = (weights.mean_cross_track*mean/scale
             + weights.terminal_cross_track*cross_tracks[-1]/scale
             + weights.progress_deficit*deficit/scale + weights.rudder_effort*rudder
             + weights.shaft_deviation*shaft
             + (0 if gap is None else weights.conditional_clearance/(1+max(0, gap)/scale)))
    if not isfinite(score):
        raise ValueError("nonfinite ranking score")
    return RankingMetrics(mean, cross_tracks[-1], achieved, deficit, rudder, shaft, gap, score)


def plan_local_trajectories(
    *, profile: VesselProfile, domain: DynamicDomainProfile, condition_id: str,
    initial: ShipState, current: Actuators, own_id: str, route: RouteReference,
    limits: ResearchLimits, rollout_config: RolloutConfig, screen_config: DomainScreenConfig,
    rule_config: RuleProxyConfig, weights: RankingWeights, assessor: EncounterAssessor,
    contacts: Sequence[PlanningContact], water: StaticWater | None, now_s: float,
    traffic_snapshot_complete: bool, zero_current_no_wind: bool,
    navigation_regime: NavigationRegime, visibility: Visibility, own_status: VesselStatus,
    joint_mode: JointPlanningMode = JointPlanningMode.PAIRWISE_REVIEW,
) -> LocalPlan:
    """Bounded offline candidate preference; pass explicit applicability and evidence.

    No unsafe best-effort fallback. Unknowns, missing latched contacts, multiple
    duties (unless the explicit bounded compatible-duty intersection is enabled)
    or unsupported scope prevent a preferred candidate. Candidate rank
    is a conditional analysis result, never a control authorization.
    """
    if not zero_current_no_wind:
        raise ValueError("P5.4 rollout only supports explicit zero-current/no-wind scenarios")
    if not isfinite(now_s) or not own_id.strip():
        raise ValueError("finite assessment time and own ID required")
    if (profile.navigation_geometry is None or profile.navigation_geometry != domain.geometry
            or (profile.profile_id, domain.geometry.loading_id, condition_id)
            != (limits.profile_id, limits.loading_id, limits.condition_id)
            or profile.profile_id != domain.profile_id
            or condition_id != domain.manoeuvre.condition_id):
        raise ValueError("model, geometry, actuator limits and domain scenario must match")
    if (profile.nominal_speed_mps is None or profile.nominal_shaft_rate_rps is None
            or not limits.shaft_min_rps <= profile.nominal_shaft_rate_rps <= limits.shaft_max_rps
            or (profile.rudder_max_deg is not None
                and limits.rudder_max_rad > radians(profile.rudder_max_deg)+1e-12)
            or (profile.rudder_rate_deg_s is not None
                and limits.rudder_rate_radps > radians(profile.rudder_rate_deg_s)+1e-12)):
        raise ValueError("profile nominal or explicit actuator limits inconsistent")
    if (screen_config.horizon_s != rollout_config.horizon_s
            or rollout_config.step_s > screen_config.max_segment_s
            or not rollout_config.step_s <= rule_config.action_window_s
            <= rollout_config.horizon_s):
        raise ValueError("screen/rule time grids must match rollout scope")
    ids = [c.path.vessel_id for c in contacts]
    if own_id in ids or len(set(ids)) != len(ids):
        raise ValueError("duplicate contact or own ID")
    reasons = _motion_reason(initial, current, limits)
    if reasons is not None:
        raise ValueError(f"initial state outside explicit scenario: {reasons}")
    if not all(isfinite(now_s+t) for t in rollout_config.offsets_s):
        raise ValueError("nonfinite absolute rollout grid")
    navigation_regime = NavigationRegime(navigation_regime)
    visibility = Visibility(visibility)
    own_status = VesselStatus(own_status)
    applicable = (navigation_regime == NavigationRegime.INTERNATIONAL_OPEN_WATER
                  and visibility == Visibility.IN_SIGHT
                  and own_status == VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY)
    joint_mode = JointPlanningMode(joint_mode)
    targets = tuple(c.path for c in contacts)
    # Only one assessment snapshot for all candidates. Do not update Rule 13
    # state at simulated times or release a duty using a predicted passage.
    anchor = (assessor.reference_heading(own_id)
              if isinstance(assessor, ContinuingEncounterAssessor) else None)
    intents = _intents(rollout_config, anchor)
    records = []
    for intent in intents:
        points, motion = _rollout(
            intent, profile, initial, current, route, limits, rollout_config, now_s
        )
        path = None
        static = GateResult(GateStatus.REVIEW, "no_complete_checked_rollout")
        traffic = ()
        if motion.status == GateStatus.PASS:
            motion = _validate_rollout(points, initial, current, limits, rollout_config,
                                       domain, condition_id, now_s)
        if motion.status == GateStatus.PASS:
            path = _vessel_path(points, own_id, domain, rollout_config, now_s)
            static = _static_gate(path, domain, water, condition_id, screen_config)
            traffic = screen_dynamic_domains(
                own=path, targets=targets, domain=domain, condition_id=condition_id,
                now_s=now_s, config=screen_config,
            )
        records.append((intent, points, motion, static, traffic))
    baseline = {r.target_id: r for r in records[0][4]}
    own_observation = EncounterVessel(own_id, (initial.x_m, initial.y_m), _ground(initial),
                                      initial.heading_rad, now_s, own_status)
    # Global regime is authoritative; individual contacts cannot expand scope.
    # Retain a more restrictive/unknown per-contact visibility if supplied.
    resolved_contacts = tuple(EncounterContact(
        c.observation, replace(
            c.context, regime=navigation_regime if not applicable else c.context.regime,
            visibility=visibility if visibility != Visibility.IN_SIGHT else c.context.visibility,
            risk=_combined_risk(c.context.risk, baseline.get(c.path.vessel_id)),
        ),
    ) for c in contacts)
    encounters = assessor.assess_all(own_observation, resolved_contacts, now_s=now_s)
    evaluations = []
    for intent, points, motion, static, traffic in records:
        rules = ()
        metrics = None
        if motion.status != GateStatus.PASS:
            status = (CandidateStatus.BLOCKED if motion.status == GateStatus.BLOCK
                      else CandidateStatus.ROLLOUT_FAILED)
            reason = motion.reason
        else:
            rules = tuple(_rule_gate(a, points, target, rule_config)
                          for a, target in zip(encounters.assessments, targets))
            if (static.status == GateStatus.BLOCK
                    or any(r.status == ScreenStatus.POTENTIAL_CONFLICT for r in traffic)
                    or any(r.result.status == GateStatus.BLOCK for r in rules)):
                status, reason = CandidateStatus.BLOCKED, "one_or_more_candidate_gates_blocked"
            elif (static.status != GateStatus.PASS or any(r.status != CLEAR for r in traffic)
                  or any(r.result.status != GateStatus.PASS for r in rules)
                  or not applicable or not traffic_snapshot_complete
                  or rollout_config.heading_error_bound_rad is None
                  or encounters.unobserved_latched_overtaking_targets
                  or encounters.unobserved_continuation_targets):
                status, reason = CandidateStatus.REVIEW, "incomplete_or_unsupported_evidence"
            else:
                try:
                    metrics = _metrics(
                        points, route, profile, limits, rollout_config, weights, traffic
                    )
                    status, reason = CandidateStatus.ELIGIBLE, "conditional_candidate_gates_passed"
                except (ValueError, OverflowError):
                    status, reason = CandidateStatus.REVIEW, "ranking_metric_unavailable"
        evaluations.append(CandidateEvaluation(intent, status, reason, points, motion, static,
                                               traffic, rules, metrics))
    eligible = sorted((c for c in evaluations if c.status == CandidateStatus.ELIGIBLE),
                      key=lambda c: (c.metrics.score, c.intent.candidate_id))
    ranked = tuple(c.intent.candidate_id for c in eligible)
    active = tuple(a for a in encounters.assessments
                   if a.own_responsibility != Responsibility.NONE)
    # This deliberately narrow joint gate resolves only the P5.2 "more
    # than one active duty" trigger, not any individual uncertainty.
    compatible = (
        joint_mode == JointPlanningMode.COMPATIBLE_GIVE_WAY
        and len(active) > 1 and not encounters.mixed_pairwise_duties
        and not encounters.unresolved_targets
        and not encounters.unobserved_latched_overtaking_targets
        and not encounters.unobserved_continuation_targets
        and all(not a.review_required and not a.conservative_assumption
                and a.encounter in (EncounterType.HEAD_ON, EncounterType.CROSSING_GIVE_WAY)
                for a in active)
        and all(not a.review_required for a in encounters.assessments)
    )
    joint_resolution = ("compatible_active_duty_candidate_intersection" if compatible else
                        "joint_or_pairwise_review_preserved" if encounters.requires_joint_review
                        else "no_joint_review_trigger")
    global_review = (not applicable or not traffic_snapshot_complete
                     or (encounters.requires_joint_review and not compatible))
    if ranked and not global_review:
        status, reason, preferred = PlanStatus.RANKED, "conditional_research_ranking", ranked[0]
    elif global_review or any(c.status in (CandidateStatus.REVIEW, CandidateStatus.ROLLOUT_FAILED)
                              for c in evaluations):
        status, reason, preferred = PlanStatus.REVIEW, "no_preference_without_external_review", None
    else:
        status, reason, preferred = PlanStatus.NO_ELIGIBLE, "no_candidate_passed_all_gates", None
    return LocalPlan(status, reason, encounters, tuple(evaluations), ranked, preferred,
                     profile.profile_id, condition_id, joint_resolution)
