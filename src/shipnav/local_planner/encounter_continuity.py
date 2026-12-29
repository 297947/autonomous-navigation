"""Opt-in P5.6 research history for previously unambiguous encounters.

Preserves the original action reference only under explicitly bounded, fresh
observations and checked own-ship simulator execution. It is not a legal rule
that freezes encounter classification, and is not an onboard controller.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from math import atan2, hypot, isfinite, pi

from shipnav.global_planner.route_tracking import wrap_angle_rad
from shipnav.local_planner.colregs import (
    CommittedMotion,
    EncounterAssessment,
    EncounterAssessor,
    EncounterConfig,
    EncounterContact,
    EncounterContinuation,
    EncounterType,
    EncounterVessel,
    MultiEncounterAssessment,
    NavigationContext,
    Responsibility,
    RiskEvidence,
    StandOnDuty,
    StandOnStage,
    assess_encounter,
)


@dataclass(frozen=True)
class ContinuationPolicy:
    max_episode_age_s: float
    max_observation_gap_s: float
    max_target_heading_change_rad: float
    max_target_course_change_rad: float
    max_target_speed_change_mps: float
    max_target_innovation_m: float
    max_own_course_change_rad: float
    max_committed_samples: int
    continue_overtaking: bool = False

    def __post_init__(self) -> None:
        if type(self.continue_overtaking) is not bool:
            raise ValueError("overtaking continuation needs explicit boolean opt-in")
        if not all(isfinite(v) and v > 0 for v in (
            self.max_episode_age_s, self.max_observation_gap_s,
            self.max_target_heading_change_rad, self.max_target_course_change_rad,
            self.max_target_speed_change_mps, self.max_target_innovation_m,
            self.max_own_course_change_rad,
        )) or max(self.max_target_heading_change_rad, self.max_target_course_change_rad,
                  self.max_own_course_change_rad) >= pi/2:
            raise ValueError("finite positive bounded continuation thresholds required")
        if type(self.max_committed_samples) is not int or self.max_committed_samples < 2:
            raise ValueError("explicit finite committed history budget required")


@dataclass
class _Episode:
    initial: EncounterAssessment
    own_initial: EncounterVessel
    target_initial: EncounterVessel
    target_latest: EncounterVessel
    own_latest: EncounterVessel
    motion: list[CommittedMotion]
    invalid: str | None = None


def _motion(v: EncounterVessel) -> CommittedMotion:
    vx, vy = v.ground_velocity_mps
    return CommittedMotion(v.observed_at_s, atan2(vy, vx), hypot(vx, vy))


class ContinuingEncounterAssessor(EncounterAssessor):
    """Adds bounded history to P5.2; Rule 13 duty remains the original latch."""

    def __init__(self, config: EncounterConfig, policy: ContinuationPolicy) -> None:
        super().__init__(config)
        self.policy = policy
        # Directed keys: history is about this own ship's committed action.
        self._episodes: dict[tuple[str, str], _Episode] = {}

    def has_episode(self, own_id: str, target_id: str) -> bool:
        return (own_id, target_id) in self._episodes

    def reference_heading(self, own_id: str) -> float | None:
        entries = [e for (own, _), e in self._episodes.items()
                   if own == own_id and e.invalid is None]
        if not entries:
            return None
        # Oldest episode supplies an absolute heading lattice; all pair gates
        # still use their own references and are independently intersected.
        oldest = min(entries, key=lambda e: (e.own_initial.observed_at_s,
                                             e.target_initial.vessel_id))
        return oldest.own_initial.heading_rad

    def committed_motion_reason(self, own: EncounterVessel) -> str | None:
        """Bound the history budget before committing another simulator step."""
        for (own_id, _), episode in self._episodes.items():
            if own_id != own.vessel_id:
                continue
            if episode.invalid is not None:
                return episode.invalid
            if (own.observed_at_s <= episode.own_latest.observed_at_s
                    or len(episode.motion) >= self.policy.max_committed_samples
                    or hypot(*own.ground_velocity_mps) < self.config.min_ground_speed_mps):
                return "committed_motion_history_invalid_or_exhausted"
            if (own.observed_at_s-episode.own_initial.observed_at_s
                    > self.policy.max_episode_age_s
                    or own.observed_at_s-episode.target_latest.observed_at_s
                    > self.policy.max_observation_gap_s):
                return "episode_or_observation_gap_budget_exceeded"
            if abs(wrap_angle_rad(_motion(own).course_rad-episode.motion[0].course_rad)
                   ) > self.policy.max_own_course_change_rad:
                return "committed_own_course_outside_continuation_bound"
        return None

    def record_committed(self, own: EncounterVessel) -> None:
        """Called only after MMG replay, static and truth gates commit a step."""
        reason = self.committed_motion_reason(own)
        for (own_id, _), episode in self._episodes.items():
            if own_id != own.vessel_id:
                continue
            if reason is not None:
                episode.invalid = reason
                continue
            episode.own_latest = own
            episode.motion.append(_motion(own))

    def _reference(
        self, episode: _Episode, raw: EncounterAssessment, retained: bool,
    ) -> EncounterContinuation:
        first = episode.motion[0]
        assert episode.own_initial.heading_rad is not None
        return EncounterContinuation(
            first.time_s, episode.own_initial.heading_rad, first.course_rad, first.speed_mps,
            self.policy.max_own_course_change_rad, tuple(episode.motion),
            raw.encounter, raw.reason, retained,
        )

    def _invalid_reason(
        self, e: _Episode, own: EncounterVessel, target: EncounterVessel,
        context: NavigationContext, raw: EncounterAssessment, now: float,
    ) -> str | None:
        p = self.policy
        if e.invalid is not None:
            return e.invalid
        if (own != e.own_latest or own.observed_at_s != now or target.observed_at_s != now):
            return "fresh_observations_and_exact_committed_own_state_required"
        age = now-e.own_initial.observed_at_s
        gap = now-e.target_latest.observed_at_s
        if not 0 <= age <= p.max_episode_age_s or not 0 <= gap <= p.max_observation_gap_s:
            return "episode_or_observation_gap_budget_exceeded"
        if gap == 0 and target != e.target_latest:
            return "same_timestamp_target_observation_changed"
        overtaking = e.initial.encounter == EncounterType.OVERTAKING
        if overtaking:
            duty = self.active_duty(own.vessel_id, target.vessel_id)
            if (duty is None or duty.conservative_assumption
                    or duty.overtaking_vessel_id != e.initial.overtaking_vessel_id):
                return "overtaking_history_mismatch"
        # Crossing the stern-sector boundary cannot cancel a confirmed own
        # give-way duty. Never infer stand-on privileges from sector doubt.
        same_own_duty = (
            overtaking and e.initial.overtaking_vessel_id == own.vessel_id
            and raw.overtaking_vessel_id == own.vessel_id
            and raw.reason == "rule13_c_conservative_own_overtaking_assumption"
        )
        if (raw.geometry is None or raw.reason == "heading_and_ground_course_inconsistent"
                or (raw.conservative_assumption and not same_own_duty)
                or (raw.encounter == EncounterType.OVERTAKING and (
                    not overtaking or raw.overtaking_vessel_id != e.initial.overtaking_vessel_id
                ))
                or context.risk == RiskEvidence.DOUBT):
            return "instantaneous_evidence_unresolved_or_possible_rule13"
        if (e.initial.own_responsibility == Responsibility.STAND_ON
                and context.stand_on_stage != StandOnStage.INITIAL):
            return "stand_on_stage_changed_requires_review"
        anchor = e.target_initial
        assert anchor.heading_rad is not None and target.heading_rad is not None
        t0, t1 = _motion(anchor), _motion(target)
        if (abs(wrap_angle_rad(target.heading_rad-anchor.heading_rad))
                > p.max_target_heading_change_rad
                or abs(wrap_angle_rad(t1.course_rad-t0.course_rad))
                > p.max_target_course_change_rad
                or abs(t1.speed_mps-t0.speed_mps) > p.max_target_speed_change_mps):
            return "target_motion_changed_beyond_continuation_bounds"
        x, y = e.target_latest.position_m
        vx, vy = e.target_latest.ground_velocity_mps
        if hypot(target.position_m[0]-x-gap*vx, target.position_m[1]-y-gap*vy
                 ) > p.max_target_innovation_m:
            return "target_position_innovation_exceeds_continuation_bound"
        return None

    def assess(
        self, own: EncounterVessel, target: EncounterVessel, context: NavigationContext,
        *, now_s: float,
    ) -> EncounterAssessment:
        key = (own.vessel_id, target.vessel_id)
        episode = self._episodes.get(key)
        if episode is None:
            raw = super().assess(own, target, context, now_s=now_s)
            acquire = raw.encounter in (
                EncounterType.HEAD_ON, EncounterType.CROSSING_GIVE_WAY,
                EncounterType.CROSSING_STAND_ON,
            ) or (self.policy.continue_overtaking and raw.encounter == EncounterType.OVERTAKING
                  and not raw.retained_overtaking_duty and not raw.conservative_assumption)
            if (acquire
                    and not raw.review_required and context.risk == RiskEvidence.POTENTIAL
                    and own.observed_at_s == target.observed_at_s == now_s):
                episode = _Episode(raw, own, target, target, own, [_motion(own)])
                self._episodes[key] = episode
                return replace(raw, continuation=self._reference(episode, raw, False))
            return raw
        # Keep the *instantaneous* assessment visible. Do not accidentally
        # acquire a new Rule 13 latch based on geometry changed by own action.
        # Possible new Rule 13 is instead a mandatory-review result.
        raw = assess_encounter(own, target, context, self.config, now_s=now_s)
        why = self._invalid_reason(episode, own, target, context, raw, now_s)
        if why is not None:
            episode.invalid = why
            return replace(raw, encounter=EncounterType.UNCLASSIFIED,
                           own_responsibility=Responsibility.UNRESOLVED,
                           target_responsibility=Responsibility.UNRESOLVED,
                           review_required=True, reason=why,
                           stand_on_duty=StandOnDuty.NOT_APPLICABLE,
                           continuation=self._reference(episode, raw, True))
        episode.target_latest = target
        self._last_time[self._key(*key)] = now_s
        return replace(
            episode.initial, risk=context.risk, geometry=raw.geometry,
            retained_overtaking_duty=episode.initial.encounter == EncounterType.OVERTAKING,
            reason="bounded_committed_encounter_continuation",
            continuation=self._reference(episode, raw, True),
        )

    def confirm_past_and_clear(self, own_id: str, target_id: str, *, assessed_at_s: float) -> bool:
        latch = super().confirm_past_and_clear(own_id, target_id, assessed_at_s=assessed_at_s)
        return self._episodes.pop((own_id, target_id), None) is not None or latch

    def assess_all(
        self, own: EncounterVessel, contacts: Sequence[EncounterContact], *, now_s: float,
    ) -> MultiEncounterAssessment:
        result = super().assess_all(own, contacts, now_s=now_s)
        ids = {c.target.vessel_id for c in contacts}
        missing = tuple(sorted(target for own_id, target in self._episodes
                               if own_id == own.vessel_id and target not in ids))
        for target in missing:
            episode = self._episodes[(own.vessel_id, target)]
            episode.invalid = "missing_episode_target_requires_review"
        return replace(result, unobserved_continuation_targets=missing,
                       requires_joint_review=result.requires_joint_review or bool(missing))
