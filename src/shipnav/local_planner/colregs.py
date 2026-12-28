"""P5.2 research-only COLREGs encounter and responsibility candidates.

Scope: international open water, vessels in sight of each other, ordinary
power-driven vessels underway. Rule 13 is considered before Rules 14/15.
This module does not issue helm commands, decide that navigation is safe, or
implement special/local/Rule 19 situations. All tolerances apart from the
Rule 13 stern-sector angle are configurable research approximations.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from enum import StrEnum
from math import atan2, degrees, hypot, isfinite, pi

from shipnav.local_planner.traffic_screen import ScreenStatus, TimedTarget


class EncounterType(StrEnum):
    HEAD_ON = "head_on"
    CROSSING_GIVE_WAY = "crossing_give_way"
    CROSSING_STAND_ON = "crossing_stand_on"
    OVERTAKING = "overtaking"
    NONE = "none"
    UNCLASSIFIED = "unclassified"


class NavigationRegime(StrEnum):
    INTERNATIONAL_OPEN_WATER = "international_open_water"
    NARROW_CHANNEL = "narrow_channel"
    TRAFFIC_SEPARATION_SCHEME = "traffic_separation_scheme"
    INLAND_OR_LOCAL = "inland_or_local"
    UNKNOWN = "unknown"


class Visibility(StrEnum):
    IN_SIGHT = "in_sight"
    NOT_IN_SIGHT_RESTRICTED = "not_in_sight_restricted_visibility"
    NOT_IN_SIGHT_OTHER = "not_in_sight_other"
    UNKNOWN = "unknown"


class VesselStatus(StrEnum):
    ORDINARY_POWER_DRIVEN_UNDERWAY = "ordinary_power_driven_underway"
    SAILING = "sailing"
    FISHING = "fishing"
    NOT_UNDER_COMMAND = "not_under_command"
    RESTRICTED_MANOEUVRABILITY = "restricted_manoeuvrability"
    CONSTRAINED_BY_DRAFT = "constrained_by_draft"
    AT_ANCHOR_OR_AGROUND = "at_anchor_or_aground"
    OTHER_OR_UNKNOWN = "other_or_unknown"


class RiskEvidence(StrEnum):
    POTENTIAL = "potential_collision_risk"
    DOUBT = "collision_risk_not_excluded"
    NOMINAL_CLEAR_ONLY = "no_nominal_conflict_not_no_risk"
    INDEPENDENTLY_ASSESSED_NO_RISK = "independently_assessed_no_risk"


def risk_evidence_from_screen(status: ScreenStatus) -> RiskEvidence:
    """Preserve the distinction between a nominal geometric screen and Rule 7."""
    status = ScreenStatus(status)
    if status == ScreenStatus.POTENTIAL_CONFLICT:
        return RiskEvidence.POTENTIAL
    if status == ScreenStatus.NO_NOMINAL_CONFLICT:
        return RiskEvidence.NOMINAL_CLEAR_ONLY
    return RiskEvidence.DOUBT


class Responsibility(StrEnum):
    GIVE_WAY = "give_way"
    STAND_ON = "stand_on"
    MUTUAL_HEAD_ON = "mutual_head_on"
    NONE = "none"
    UNRESOLVED = "unresolved"


class StandOnStage(StrEnum):
    """External assessments; not inferred from TCPA, distance or these rules."""

    UNKNOWN = "unknown"
    INITIAL = "initial"
    GIVE_WAY_ACTION_INADEQUATE = "give_way_action_inadequate"
    GIVE_WAY_ALONE_INSUFFICIENT = "give_way_alone_insufficient"


class StandOnDuty(StrEnum):
    NOT_APPLICABLE = "not_applicable"
    MONITOR_AND_ASSESS_RULE17 = "monitor_and_assess_rule17"
    INITIALLY_KEEP_COURSE_SPEED = "initially_keep_course_speed"
    MAY_ACT_UNDER_17_A_II = "may_act_under_rule_17_a_ii"
    MUST_AID_AVOIDANCE_UNDER_17_B = "must_aid_avoidance_under_rule_17_b"


@dataclass(frozen=True)
class NavigationContext:
    regime: NavigationRegime
    visibility: Visibility
    risk: RiskEvidence
    stand_on_stage: StandOnStage = StandOnStage.UNKNOWN

    def __post_init__(self) -> None:
        for field, cls in (("regime", NavigationRegime), ("visibility", Visibility),
                           ("risk", RiskEvidence), ("stand_on_stage", StandOnStage)):
            object.__setattr__(self, field, cls(getattr(self, field)))


def _pair(value: Sequence[float]) -> tuple[float, float]:
    if len(value) != 2 or not all(isfinite(v) for v in value):
        raise ValueError("position and velocity must be finite ENU pairs")
    return float(value[0]), float(value[1])


@dataclass(frozen=True)
class EncounterVessel:
    vessel_id: str
    position_m: tuple[float, float]
    ground_velocity_mps: tuple[float, float]
    heading_rad: float | None
    observed_at_s: float
    status: VesselStatus

    def __post_init__(self) -> None:
        if not self.vessel_id.strip() or not isfinite(self.observed_at_s):
            raise ValueError("vessel ID and finite observation timestamp required")
        object.__setattr__(self, "position_m", _pair(self.position_m))
        object.__setattr__(self, "ground_velocity_mps", _pair(self.ground_velocity_mps))
        object.__setattr__(self, "status", VesselStatus(self.status))
        if self.heading_rad is not None and not isfinite(self.heading_rad):
            raise ValueError("heading must be finite or explicitly unavailable")

    @classmethod
    def from_timed_target(cls, target: TimedTarget, *, status: VesselStatus):
        """Heading is explicit ENU CCW from east; never infer it from COG."""
        s = target.state
        return cls(s.target_id, (s.x_m, s.y_m),
                   (s.velocity_x_mps, s.velocity_y_mps),
                   s.heading_rad, target.observed_at_s, status)


@dataclass(frozen=True)
class EncounterConfig:
    max_observation_age_s: float
    min_ground_speed_mps: float
    min_closing_speed_mps: float
    head_on_ahead_deg: float
    reciprocal_course_tolerance_deg: float
    parallel_course_tolerance_deg: float
    max_heading_course_difference_deg: float
    bearing_uncertainty_deg: float
    course_uncertainty_deg: float

    def __post_init__(self) -> None:
        values = tuple(self.__dict__.values())
        if not all(isfinite(v) for v in values):
            raise ValueError("encounter configuration must be finite")
        if (self.max_observation_age_s < 0 or self.min_ground_speed_mps <= 0
                or self.min_closing_speed_mps < 0):
            raise ValueError("invalid timestamp, course-speed or closing-speed settings")
        if (not 0 < self.head_on_ahead_deg < 45
                or not 0 < self.reciprocal_course_tolerance_deg < 45
                or not 0 < self.parallel_course_tolerance_deg < 45
                or not 0 <= self.max_heading_course_difference_deg < 90
                or not 0 <= self.bearing_uncertainty_deg < self.head_on_ahead_deg
                or not 0 <= self.course_uncertainty_deg < min(
                    self.reciprocal_course_tolerance_deg, self.parallel_course_tolerance_deg
                )):
            raise ValueError("invalid angle thresholds or uncertainty margins")


@dataclass(frozen=True)
class EncounterGeometry:
    range_m: float
    closing_speed_mps: float
    own_relative_bearing_deg: float
    target_relative_bearing_deg: float
    course_difference_deg: float
    own_heading_course_difference_deg: float
    target_heading_course_difference_deg: float


@dataclass(frozen=True)
class CommittedMotion:
    time_s: float
    course_rad: float
    speed_mps: float


@dataclass(frozen=True)
class EncounterContinuation:
    """Research-only episode reference, never a new legal classification."""

    acquired_at_s: float
    reference_heading_rad: float
    reference_course_rad: float
    reference_speed_mps: float
    max_own_course_change_rad: float
    committed_motion: tuple[CommittedMotion, ...]
    instantaneous_encounter: EncounterType
    instantaneous_reason: str
    retained: bool


@dataclass(frozen=True)
class EncounterAssessment:
    own_id: str
    target_id: str
    encounter: EncounterType
    own_responsibility: Responsibility
    target_responsibility: Responsibility
    risk: RiskEvidence
    applicable_rules: tuple[int, ...]
    reason: str
    review_required: bool
    stand_on_duty: StandOnDuty = StandOnDuty.NOT_APPLICABLE
    geometry: EncounterGeometry | None = None
    overtaking_vessel_id: str | None = None
    conservative_assumption: bool = False
    retained_overtaking_duty: bool = False
    continuation: EncounterContinuation | None = None


def _wrap(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


def _cross(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0]*b[1] - a[1]*b[0]


# Rule 13(b): more than 22.5 degrees abaft the beam.
_STERN_SECTOR_DEG = 112.5


def _at(vessel: EncounterVessel, now_s: float) -> tuple[float, float]:
    dt = now_s - vessel.observed_at_s
    x, y = vessel.position_m
    vx, vy = vessel.ground_velocity_mps
    return x + dt*vx, y + dt*vy


def _stand_on(stage: StandOnStage) -> StandOnDuty:
    return {
        StandOnStage.UNKNOWN: StandOnDuty.MONITOR_AND_ASSESS_RULE17,
        StandOnStage.INITIAL: StandOnDuty.INITIALLY_KEEP_COURSE_SPEED,
        StandOnStage.GIVE_WAY_ACTION_INADEQUATE: StandOnDuty.MAY_ACT_UNDER_17_A_II,
        StandOnStage.GIVE_WAY_ALONE_INSUFFICIENT: StandOnDuty.MUST_AID_AVOIDANCE_UNDER_17_B,
    }[stage]


def assess_encounter(
    own: EncounterVessel,
    target: EncounterVessel,
    context: NavigationContext,
    config: EncounterConfig,
    *,
    now_s: float,
    retained_overtaker_id: str | None = None,
) -> EncounterAssessment:
    """Return explainable rule candidates for one time-aligned research pair.

    ENU heading is CCW from east, relative bearing positive to port (negative
    starboard). Ground-course difference derives from ground velocity, never
    from through-water sway or yaw. For fresh data we time-align positions at
    constant ground velocity; no heading extrapolation is assumed.
    """
    if own.vessel_id == target.vessel_id or not isfinite(now_s):
        raise ValueError("distinct vessel IDs and finite now_s are required")
    if retained_overtaker_id is not None and retained_overtaker_id not in (
        own.vessel_id, target.vessel_id
    ):
        raise ValueError("retained overtaker must be one of the pair")
    own_id, target_id = own.vessel_id, target.vessel_id
    geometry = None

    def unknown(reason: str, rules=(7,), *, assumption=False) -> EncounterAssessment:
        return EncounterAssessment(
            own_id, target_id, EncounterType.UNCLASSIFIED, Responsibility.UNRESOLVED,
            Responsibility.UNRESOLVED, context.risk, rules, reason, True,
            geometry=geometry, overtaking_vessel_id=retained_overtaker_id,
            conservative_assumption=assumption,
            retained_overtaking_duty=retained_overtaker_id is not None,
        )

    def assigned(encounter, responsibility, other, rules, reason, *, assumption=False,
                 overtaker=None, retained=False) -> EncounterAssessment:
        duty = (_stand_on(context.stand_on_stage)
                if responsibility == Responsibility.STAND_ON else StandOnDuty.NOT_APPLICABLE)
        return EncounterAssessment(
            own_id, target_id, encounter, responsibility, other, context.risk, rules,
            reason, assumption or (
                encounter != EncounterType.NONE and context.risk != RiskEvidence.POTENTIAL
            ) or (
                responsibility == Responsibility.STAND_ON
                and context.stand_on_stage != StandOnStage.INITIAL
            ), duty, geometry, overtaker, assumption, retained,
        )

    def overtaking(overtaker: str, reason: str, *, assumption=False, retained=False):
        own_gives = overtaker == own_id
        return assigned(
            EncounterType.OVERTAKING,
            Responsibility.GIVE_WAY if own_gives else Responsibility.STAND_ON,
            Responsibility.STAND_ON if own_gives else Responsibility.GIVE_WAY,
            (7, 13, 16, 17), reason, assumption=assumption, overtaker=overtaker,
            retained=retained,
        )

    for vessel in (own, target):
        if not 0 <= now_s - vessel.observed_at_s <= config.max_observation_age_s:
            return unknown("stale_or_future_observation")
    if context.regime != NavigationRegime.INTERNATIONAL_OPEN_WATER:
        relevant = (7, 9) if context.regime == NavigationRegime.NARROW_CHANNEL else (
            (7, 10) if context.regime == NavigationRegime.TRAFFIC_SEPARATION_SCHEME else (7,)
        )
        return unknown("navigation_regime_out_of_scope", relevant)
    if context.visibility != Visibility.IN_SIGHT:
        rules = (7, 19) if context.visibility == Visibility.NOT_IN_SIGHT_RESTRICTED else (7, 11)
        return unknown("in_sight_rules_not_established", rules)
    if any(v.status != VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY for v in (own, target)):
        return unknown("vessel_status_or_special_responsibility_out_of_scope", (7, 13, 18))

    # Rule 13(d): persistence is external history, not a function of current CPA.
    if retained_overtaker_id is not None:
        return overtaking(retained_overtaker_id, "rule13_duty_retained_until_confirmed_past_clear",
                          retained=True)

    p_own, p_target = _at(own, now_s), _at(target, now_s)
    rx, ry = p_target[0]-p_own[0], p_target[1]-p_own[1]
    distance = hypot(rx, ry)
    if not isfinite(distance) or distance <= 1e-9:
        return unknown("coincident_or_invalid_position")
    if own.heading_rad is None or target.heading_rad is None:
        return unknown("heading_unavailable_never_substituted_with_course")
    u, v = own.ground_velocity_mps, target.ground_velocity_mps
    if min(hypot(*u), hypot(*v)) < config.min_ground_speed_mps:
        return unknown("ground_course_undefined_at_low_speed")
    own_cog, target_cog = atan2(u[1], u[0]), atan2(v[1], v[0])
    own_drift = abs(degrees(_wrap(own_cog-own.heading_rad)))
    target_drift = abs(degrees(_wrap(target_cog-target.heading_rad)))
    bearing = atan2(ry, rx)
    own_bearing = degrees(_wrap(bearing-own.heading_rad))
    target_bearing = degrees(_wrap(bearing+pi-target.heading_rad))
    course_diff = abs(degrees(_wrap(target_cog-own_cog)))
    closing = -(rx*(v[0]-u[0])+ry*(v[1]-u[1]))/distance
    if not isfinite(closing):
        return unknown("invalid_relative_motion")
    geometry = EncounterGeometry(distance, closing, own_bearing, target_bearing,
                                 course_diff, own_drift, target_drift)
    if max(own_drift, target_drift) > config.max_heading_course_difference_deg:
        return unknown("heading_and_ground_course_inconsistent")
    if closing <= config.min_closing_speed_mps:
        if context.risk == RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK:
            return assigned(EncounterType.NONE, Responsibility.NONE, Responsibility.NONE,
                            (7,), "independently_assessed_no_risk_and_not_approaching")
        return unknown("not_closing_or_insufficient_relative_motion")

    # The observed aspect is measured relative to the *overtaken* vessel heading.
    # Do not require parallel courses: Rule 13 has precedence over crossing.
    own_as_overtaker = abs(target_bearing)
    target_as_overtaker = abs(own_bearing)
    eps = config.bearing_uncertainty_deg
    own_possible = own_as_overtaker >= _STERN_SECTOR_DEG - eps
    target_possible = target_as_overtaker >= _STERN_SECTOR_DEG - eps
    if own_possible and target_possible:
        return unknown("ambiguous_overtaker_identity", (7, 13), assumption=True)
    if own_possible:
        clear = own_as_overtaker > _STERN_SECTOR_DEG + eps
        return overtaking(own_id, "own_approaching_from_target_stern_sector" if clear else
                          "rule13_c_conservative_own_overtaking_assumption", assumption=not clear)
    if target_possible:
        if target_as_overtaker > _STERN_SECTOR_DEG + eps:
            return overtaking(target_id, "target_approaching_from_own_stern_sector")
        # Doubt about the other vessel is not permission to claim stand-on duties.
        return unknown("possible_target_overtaking_stand_on_not_assigned", (7, 13),
                       assumption=True)

    if context.risk == RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK:
        return assigned(EncounterType.NONE, Responsibility.NONE, Responsibility.NONE,
                        (7,), "independently_assessed_no_risk_no_overtaking")
    if context.risk == RiskEvidence.NOMINAL_CLEAR_ONLY:
        return unknown("nominal_screen_does_not_establish_rule7_no_risk")

    ahead = max(abs(own_bearing), abs(target_bearing))
    reciprocal_error = 180.0-course_diff
    ceps = config.course_uncertainty_deg
    if (ahead <= config.head_on_ahead_deg+eps
            and reciprocal_error <= config.reciprocal_course_tolerance_deg+ceps):
        certain = (ahead <= config.head_on_ahead_deg-eps
                   and reciprocal_error <= config.reciprocal_course_tolerance_deg-ceps)
        return assigned(
            EncounterType.HEAD_ON, Responsibility.MUTUAL_HEAD_ON,
            Responsibility.MUTUAL_HEAD_ON, (7, 14),
            "reciprocal_courses_mutual_ahead" if certain else "rule14_c_head_on_assumption",
            assumption=not certain,
        )

    if (course_diff <= config.parallel_course_tolerance_deg+ceps
            or reciprocal_error <= config.reciprocal_course_tolerance_deg+ceps):
        return unknown("near_parallel_or_reciprocal_geometry_not_resolved", (7, 14, 15))
    # Crossing requires forward intersection of course rays (a conservative
    # geometric approximation; time/clearance evidence is separate).
    den = _cross(u, v)
    if abs(den) <= 1e-12:
        return unknown("crossing_course_intersection_unresolved", (7, 15))
    t_own, t_target = _cross((rx, ry), v)/den, _cross((rx, ry), u)/den
    if min(t_own, t_target) < 0:
        return unknown("course_ray_intersection_not_forward_for_both", (7, 15))
    if abs(own_bearing) <= eps or abs(target_bearing) <= eps or own_bearing*target_bearing > 0:
        return unknown("crossing_side_uncertain_or_nonreciprocal", (7, 15))
    if own_bearing < 0:
        return assigned(EncounterType.CROSSING_GIVE_WAY, Responsibility.GIVE_WAY,
                        Responsibility.STAND_ON, (7, 15, 16, 17),
                        "target_on_own_starboard_side")
    return assigned(EncounterType.CROSSING_STAND_ON, Responsibility.STAND_ON,
                    Responsibility.GIVE_WAY, (7, 15, 16, 17),
                    "target_on_own_port_side")


def classify_encounter(*args, **kwargs) -> EncounterType:
    """Compatibility convenience; prefer the detailed assessment."""
    return assess_encounter(*args, **kwargs).encounter


@dataclass(frozen=True)
class OvertakingDuty:
    overtaking_vessel_id: str
    acquired_at_s: float
    conservative_assumption: bool


@dataclass(frozen=True)
class EncounterContact:
    target: EncounterVessel
    context: NavigationContext


@dataclass(frozen=True)
class MultiEncounterAssessment:
    assessments: tuple[EncounterAssessment, ...]
    own_give_way_to: tuple[str, ...]
    own_stand_on_against: tuple[str, ...]
    mutual_head_on_with: tuple[str, ...]
    unresolved_targets: tuple[str, ...]
    unobserved_latched_overtaking_targets: tuple[str, ...]
    mixed_pairwise_duties: bool
    requires_joint_review: bool
    unobserved_continuation_targets: tuple[str, ...] = ()


class EncounterAssessor:
    """Per-pair Rule 13 history and multi-contact aggregation, not a planner."""

    def __init__(self, config: EncounterConfig) -> None:
        self.config = config
        self._duties: dict[tuple[str, str], OvertakingDuty] = {}
        self._last_time: dict[tuple[str, str], float] = {}

    @staticmethod
    def _key(own_id: str, target_id: str) -> tuple[str, str]:
        if own_id == target_id or not own_id.strip() or not target_id.strip():
            raise ValueError("distinct nonempty vessel IDs are required")
        return (own_id, target_id) if own_id < target_id else (target_id, own_id)

    def active_duty(self, own_id: str, target_id: str) -> OvertakingDuty | None:
        return self._duties.get(self._key(own_id, target_id))

    def confirm_past_and_clear(self, own_id: str, target_id: str, *, assessed_at_s: float) -> bool:
        """Release only upon explicit external confirmation; never via CPA sign."""
        key = self._key(own_id, target_id)
        if not isfinite(assessed_at_s) or assessed_at_s < self._last_time.get(key, -float("inf")):
            raise ValueError("confirmation must be finite and not older than latest assessment")
        self._last_time[key] = assessed_at_s
        return self._duties.pop(key, None) is not None

    def assess(
        self, own: EncounterVessel, target: EncounterVessel, context: NavigationContext,
        *, now_s: float,
    ) -> EncounterAssessment:
        key = self._key(own.vessel_id, target.vessel_id)
        if not isfinite(now_s):
            raise ValueError("now must be finite")
        duty = self._duties.get(key)
        if now_s < self._last_time.get(key, -float("inf")):
            return EncounterAssessment(
                own.vessel_id, target.vessel_id, EncounterType.UNCLASSIFIED,
                Responsibility.UNRESOLVED, Responsibility.UNRESOLVED, context.risk, (7,),
                "out_of_order_assessment", True,
                overtaking_vessel_id=None if duty is None else duty.overtaking_vessel_id,
                retained_overtaking_duty=duty is not None,
            )
        self._last_time[key] = now_s
        result = assess_encounter(
            own, target, context, self.config, now_s=now_s,
            retained_overtaker_id=None if duty is None else duty.overtaking_vessel_id,
        )
        if duty is None and result.encounter == EncounterType.OVERTAKING:
            assert result.overtaking_vessel_id is not None
            self._duties[key] = OvertakingDuty(
                result.overtaking_vessel_id, now_s, result.conservative_assumption
            )
        elif duty is not None and duty.conservative_assumption:
            result = replace(result, conservative_assumption=True, review_required=True)
        return result

    def assess_all(
        self, own: EncounterVessel, contacts: Sequence[EncounterContact], *, now_s: float
    ) -> MultiEncounterAssessment:
        ids = [c.target.vessel_id for c in contacts]
        if not isfinite(now_s) or own.vessel_id in ids or len(set(ids)) != len(ids):
            raise ValueError("finite now and unique contacts distinct from own vessel required")
        assessments = tuple(self.assess(own, c.target, c.context, now_s=now_s) for c in contacts)
        give = tuple(r.target_id for r in assessments
                     if r.own_responsibility == Responsibility.GIVE_WAY)
        stand = tuple(r.target_id for r in assessments
                      if r.own_responsibility == Responsibility.STAND_ON)
        head = tuple(r.target_id for r in assessments
                     if r.own_responsibility == Responsibility.MUTUAL_HEAD_ON)
        unresolved = tuple(r.target_id for r in assessments
                           if r.own_responsibility == Responsibility.UNRESOLVED)
        missing_ids = []
        for a, b in self._duties:
            if own.vessel_id in (a, b):
                other = b if a == own.vessel_id else a
                if other not in ids:
                    missing_ids.append(other)
        missing = tuple(sorted(missing_ids))
        mixed = bool((give or head) and stand)
        return MultiEncounterAssessment(
            assessments, give, stand, head, unresolved, missing, mixed,
            bool(unresolved or missing or mixed or len(give)+len(head)+len(stand) > 1
                 or any(r.review_required for r in assessments)),
        )
