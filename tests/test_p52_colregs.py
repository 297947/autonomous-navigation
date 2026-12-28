"""Synthetic rule geometry and state-history regressions, not navigation validation."""

import math
import unittest
from dataclasses import replace

from shipnav.local_planner.colregs import (
    EncounterAssessor,
    EncounterConfig,
    EncounterContact,
    EncounterType,
    EncounterVessel,
    NavigationContext,
    NavigationRegime,
    Responsibility,
    RiskEvidence,
    StandOnDuty,
    StandOnStage,
    VesselStatus,
    Visibility,
    assess_encounter,
    classify_encounter,
    risk_evidence_from_screen,
)
from shipnav.local_planner.traffic_screen import ScreenStatus, TimedTarget, screen_traffic
from shipnav.schemas.navigation import TargetShipState
from shipnav.schemas.vessel import HullEnvelope


NORMAL = VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY
CONFIG = EncounterConfig(
    max_observation_age_s=10,
    min_ground_speed_mps=0.2,
    min_closing_speed_mps=0.05,
    head_on_ahead_deg=10,
    reciprocal_course_tolerance_deg=10,
    parallel_course_tolerance_deg=10,
    max_heading_course_difference_deg=20,
    bearing_uncertainty_deg=2,
    course_uncertainty_deg=2,
)
BASE = NavigationContext(
    NavigationRegime.INTERNATIONAL_OPEN_WATER, Visibility.IN_SIGHT,
    RiskEvidence.POTENTIAL, StandOnStage.INITIAL,
)


def vessel(tid, x, y, vx, vy, *, heading=None, t=0, status=NORMAL):
    return EncounterVessel(
        tid, (x, y), (vx, vy), math.atan2(vy, vx) if heading is None else heading, t, status,
    )


def assess(own, other, context=BASE, *, now=0, config=CONFIG):
    return assess_encounter(own, other, context, config, now_s=now)


class EncounterTests(unittest.TestCase):
    def setUp(self):
        self.own = vessel("own", 0, 0, 5, 0)
        self.head = vessel("head", 100, 0, -5, 0)
        self.give = vessel("give", 50, -50, 0, 5)
        self.stand = vessel("stand", 50, 50, 0, -5)
        self.slow = vessel("slow", 100, 0, 2, 0)

    def test_head_on_mutual_and_compatibility(self):
        r = assess(self.own, self.head)
        self.assertEqual(r.encounter, EncounterType.HEAD_ON)
        self.assertEqual(r.own_responsibility, Responsibility.MUTUAL_HEAD_ON)
        self.assertEqual(r.target_responsibility, Responsibility.MUTUAL_HEAD_ON)
        self.assertEqual(r.applicable_rules, (7, 14))
        self.assertFalse(r.review_required)
        self.assertAlmostEqual(r.geometry.course_difference_deg, 180)
        self.assertEqual(classify_encounter(self.own, self.head, BASE, CONFIG, now_s=0),
                         EncounterType.HEAD_ON)

    def test_symmetric_head_on_doubt(self):
        offset = 100 * math.tan(math.radians(11))
        r = assess(self.own, vessel("near", 100, offset, -5, 0))
        self.assertEqual(r.encounter, EncounterType.HEAD_ON)
        self.assertTrue(r.conservative_assumption)
        self.assertTrue(r.review_required)

    def test_crossing_reciprocal_responsibilities(self):
        for contact, expected, reciprocal in (
            (self.give, Responsibility.GIVE_WAY, Responsibility.STAND_ON),
            (self.stand, Responsibility.STAND_ON, Responsibility.GIVE_WAY),
        ):
            with self.subTest(contact=contact.vessel_id):
                a, b = assess(self.own, contact), assess(contact, self.own)
                self.assertEqual((a.own_responsibility, a.target_responsibility),
                                 (expected, reciprocal))
                self.assertEqual((b.own_responsibility, b.target_responsibility),
                                 (reciprocal, expected))
                self.assertEqual(a.applicable_rules, (7, 15, 16, 17))
        self.assertEqual(assess(self.own, self.give).encounter,
                         EncounterType.CROSSING_GIVE_WAY)
        self.assertEqual(assess(self.own, self.stand).encounter,
                         EncounterType.CROSSING_STAND_ON)

    def test_overtaking_not_conditioned_on_cpa_risk(self):
        for risk in RiskEvidence:
            ctx = replace(BASE, risk=risk)
            with self.subTest(risk=risk):
                a, b = assess(self.own, self.slow, ctx), assess(self.slow, self.own, ctx)
                self.assertEqual(a.encounter, EncounterType.OVERTAKING)
                self.assertEqual(b.encounter, EncounterType.OVERTAKING)
                self.assertEqual(a.overtaking_vessel_id, "own")
                self.assertEqual(b.overtaking_vessel_id, "own")
                self.assertEqual(a.own_responsibility, Responsibility.GIVE_WAY)
                self.assertEqual(b.own_responsibility, Responsibility.STAND_ON)
                self.assertIn(13, a.applicable_rules)

    def test_rule13_takes_precedence_without_parallel_course(self):
        target = vessel("t", 100, 0, 2, 1)
        r = assess(self.own, target)
        self.assertEqual(r.encounter, EncounterType.OVERTAKING)
        self.assertEqual(r.own_responsibility, Responsibility.GIVE_WAY)

    def test_rule13_boundary_conservative_asymmetry(self):
        angle = math.radians(112.5)
        own = vessel("own", 100*math.cos(angle), 100*math.sin(angle), 5, 0)
        target = vessel("t", 0, 0, 2, 0)
        a, b = assess(own, target), assess(target, own)
        self.assertEqual(a.encounter, EncounterType.OVERTAKING)
        self.assertTrue(a.conservative_assumption)
        self.assertTrue(a.review_required)
        self.assertEqual(b.own_responsibility, Responsibility.UNRESOLVED)
        self.assertTrue(b.conservative_assumption)
        self.assertIn(13, b.applicable_rules)

    def test_nominal_screen_not_rule7_clearance(self):
        nominal = replace(BASE, risk=RiskEvidence.NOMINAL_CLEAR_ONLY)
        unknown = replace(BASE, risk=RiskEvidence.DOUBT)
        independent = replace(BASE, risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK)
        self.assertEqual(assess(self.own, self.give, nominal).encounter,
                         EncounterType.UNCLASSIFIED)
        self.assertTrue(assess(self.own, self.give, unknown).review_required)
        self.assertEqual(assess(self.own, self.give, unknown).own_responsibility,
                         Responsibility.GIVE_WAY)
        r = assess(self.own, self.give, independent)
        self.assertEqual(r.encounter, EncounterType.NONE)
        self.assertFalse(r.review_required)

    def test_rule17_conditions_are_external(self):
        for stage, expected in (
            (StandOnStage.UNKNOWN, StandOnDuty.MONITOR_AND_ASSESS_RULE17),
            (StandOnStage.INITIAL, StandOnDuty.INITIALLY_KEEP_COURSE_SPEED),
            (StandOnStage.GIVE_WAY_ACTION_INADEQUATE, StandOnDuty.MAY_ACT_UNDER_17_A_II),
            (StandOnStage.GIVE_WAY_ALONE_INSUFFICIENT, StandOnDuty.MUST_AID_AVOIDANCE_UNDER_17_B),
        ):
            with self.subTest(stage=stage):
                ctx = replace(BASE, stand_on_stage=stage)
                self.assertEqual(assess(self.own, self.stand, ctx).stand_on_duty, expected)
                self.assertEqual(assess(self.own, self.give, ctx).stand_on_duty,
                                 StandOnDuty.NOT_APPLICABLE)

    def test_regime_visibility_and_special_status_gates(self):
        for regime in NavigationRegime:
            if regime != BASE.regime:
                r = assess(self.own, self.head, replace(BASE, regime=regime))
                self.assertTrue(r.review_required)
                self.assertEqual(r.own_responsibility, Responsibility.UNRESOLVED)
        for visibility in Visibility:
            if visibility != BASE.visibility:
                r = assess(self.own, self.head, replace(BASE, visibility=visibility))
                self.assertEqual(r.encounter, EncounterType.UNCLASSIFIED)
                if visibility == Visibility.NOT_IN_SIGHT_RESTRICTED:
                    self.assertIn(19, r.applicable_rules)
        for status in VesselStatus:
            if status != NORMAL:
                r = assess(self.own, replace(self.head, status=status))
                self.assertEqual(r.own_responsibility, Responsibility.UNRESOLVED)

    def test_missing_heading_low_speed_stale_future_and_drift(self):
        cases = (
            (replace(self.head, heading_rad=None),
             "heading_unavailable_never_substituted_with_course"),
            (vessel("slow", 100, 0, -0.01, 0), "ground_course_undefined_at_low_speed"),
            (replace(self.head, observed_at_s=-11), "stale_or_future_observation"),
            (replace(self.head, observed_at_s=1), "stale_or_future_observation"),
            (replace(self.head, heading_rad=0), "heading_and_ground_course_inconsistent"),
            (replace(self.head, position_m=(0, 0)), "coincident_or_invalid_position"),
        )
        for other, expected in cases:
            with self.subTest(expected=expected):
                r = assess(self.own, other)
                self.assertEqual(r.reason, expected)
                self.assertEqual(r.encounter, EncounterType.UNCLASSIFIED)

    def test_parallel_and_reciprocal_offset_unknown_not_crossing(self):
        for t in (
            vessel("parallel", 10, 50, 4, 0.05),
            vessel("reciprocal_offset", 100, 100, -5, 0),
            vessel("receding", -100, 0, -5, 0),
        ):
            with self.subTest(t=t.vessel_id):
                self.assertEqual(assess(self.own, t).encounter, EncounterType.UNCLASSIFIED)

    def test_alignment_rotation_translation(self):
        old = replace(self.head, position_m=(125, 0), observed_at_s=-5)
        r = assess(self.own, old)
        self.assertAlmostEqual(r.geometry.range_m, 100)
        phi = 0.71

        def transform(v):
            def rot(pair):
                x, y = pair
                return (x*math.cos(phi)-y*math.sin(phi), x*math.sin(phi)+y*math.cos(phi))
            pos = rot(v.position_m)
            return replace(v, position_m=(pos[0]+300, pos[1]-700),
                           ground_velocity_mps=rot(v.ground_velocity_mps),
                           heading_rad=v.heading_rad+phi)

        for target in (self.head, self.give, self.stand, self.slow):
            a, b = assess(self.own, target), assess(transform(self.own), transform(target))
            self.assertEqual(a.encounter, b.encounter)
            self.assertEqual(a.own_responsibility, b.own_responsibility)
            self.assertAlmostEqual(a.geometry.range_m, b.geometry.range_m)
            self.assertAlmostEqual(a.geometry.closing_speed_mps, b.geometry.closing_speed_mps)

    def test_screen_adapter_uses_actual_p5_result(self):
        hull = HullEnvelope(length_overall_m=30, maximum_beam_m=8, reference_offset_bound_m=0)
        target = TimedTarget(TargetShipState(
            target_id="target", x_m=100, y_m=0, velocity_x_mps=-5, velocity_y_mps=0,
            heading_rad=math.pi,
        ), 0, hull)
        result, = screen_traffic(own_position_m=(0, 0), own_ground_velocity_mps=(5, 0),
                                 own_envelope=hull, targets=(target,), now_s=0,
                                 horizon_s=30, max_target_age_s=10, additional_clearance_m=0)
        self.assertEqual(result.status, ScreenStatus.POTENTIAL_CONFLICT)
        r = assess(self.own, EncounterVessel.from_timed_target(target, status=NORMAL),
                   replace(BASE, risk=risk_evidence_from_screen(result.status)))
        self.assertEqual(r.encounter, EncounterType.HEAD_ON)
        self.assertEqual(risk_evidence_from_screen(ScreenStatus.UNKNOWN), RiskEvidence.DOUBT)
        self.assertEqual(risk_evidence_from_screen(ScreenStatus.NO_NOMINAL_CONFLICT),
                         RiskEvidence.NOMINAL_CLEAR_ONLY)

    def test_history_persists_past_cpa_and_only_externally_releases(self):
        tracker = EncounterAssessor(CONFIG)
        a = tracker.assess(self.own, self.slow, BASE, now_s=0)
        self.assertFalse(a.retained_overtaking_duty)
        own = replace(self.own, position_m=(150, 0), observed_at_s=5)
        target = replace(self.slow, position_m=(50, 0), observed_at_s=5)
        no_risk = replace(BASE, risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK)
        later = tracker.assess(own, target, no_risk, now_s=5)
        self.assertTrue(later.retained_overtaking_duty)
        self.assertEqual(later.own_responsibility, Responsibility.GIVE_WAY)
        reverse = tracker.assess(target, own, no_risk, now_s=5)
        self.assertEqual(reverse.own_responsibility, Responsibility.STAND_ON)
        self.assertEqual(tracker.assess(self.own, self.slow, BASE, now_s=0).reason,
                         "out_of_order_assessment")
        with self.assertRaises(ValueError):
            tracker.confirm_past_and_clear("own", "slow", assessed_at_s=4)
        self.assertTrue(tracker.confirm_past_and_clear("own", "slow", assessed_at_s=6))
        self.assertIsNone(tracker.active_duty("slow", "own"))
        self.assertEqual(tracker.assess(own, target, no_risk, now_s=7).encounter,
                         EncounterType.NONE)

    def test_history_visibility_loss_and_missing_latched_contact(self):
        tracker = EncounterAssessor(CONFIG)
        tracker.assess(self.own, self.slow, BASE, now_s=0)
        r = tracker.assess(self.own, self.slow,
                           replace(BASE, visibility=Visibility.NOT_IN_SIGHT_RESTRICTED),
                           now_s=1)
        self.assertTrue(r.retained_overtaking_duty)
        self.assertEqual(r.overtaking_vessel_id, "own")
        self.assertEqual(r.own_responsibility, Responsibility.UNRESOLVED)
        self.assertIsNotNone(tracker.active_duty("own", "slow"))
        multi = tracker.assess_all(self.own, (), now_s=2)
        self.assertEqual(multi.unobserved_latched_overtaking_targets, ("slow",))
        self.assertTrue(multi.requires_joint_review)

    def test_multi_target_conflict_and_duplicate(self):
        tracker = EncounterAssessor(CONFIG)
        contacts = tuple(EncounterContact(t, BASE) for t in (self.head, self.give, self.stand))
        r = tracker.assess_all(self.own, contacts, now_s=0)
        self.assertEqual(r.own_give_way_to, ("give",))
        self.assertEqual(r.own_stand_on_against, ("stand",))
        self.assertEqual(r.mutual_head_on_with, ("head",))
        self.assertTrue(r.mixed_pairwise_duties)
        self.assertTrue(r.requires_joint_review)
        with self.assertRaises(ValueError):
            tracker.assess_all(self.own, (contacts[0], contacts[0]), now_s=1)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            assess(self.own, self.own)
        with self.assertRaises(ValueError):
            replace(CONFIG, bearing_uncertainty_deg=15)
        with self.assertRaises(ValueError):
            replace(self.own, position_m=(math.nan, 0))
        with self.assertRaises(ValueError):
            assess(self.own, self.head, now=math.nan)


if __name__ == "__main__":
    unittest.main()
