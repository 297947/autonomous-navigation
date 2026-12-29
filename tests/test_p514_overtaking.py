from dataclasses import replace
from math import radians
from unittest import TestCase

import scripts.run_p511_mixed_fleet as fleet
import scripts.run_p514_overtaking as trials
from scripts.run_p54_trajectory_benchmark import ENCOUNTER_CONFIG, NORMAL, SCOPE, VISIBILITY
from scripts.run_p56_joint_colav_benchmark import policy_for
from shipnav.local_planner.colregs import (
    EncounterType,
    EncounterVessel,
    NavigationContext,
    Responsibility,
    RiskEvidence,
    StandOnStage,
)
from shipnav.local_planner.dynamic_domain import DomainState, VesselPath
from shipnav.local_planner.encounter_continuity import ContinuingEncounterAssessor
from shipnav.local_planner.noncooperative import alternatives
from shipnav.simulation.closed_loop_colav import TruthPose

RISK = NavigationContext(SCOPE, VISIBILITY, RiskEvidence.POTENTIAL, StandOnStage.INITIAL)
NOMINAL = replace(RISK, risk=RiskEvidence.NOMINAL_CLEAR_ONLY)


def vessels(t):
    return (EncounterVessel("A", (4.5*t, 0), (4.5, 0), 0, t, NORMAL),
            EncounterVessel("B", (140+2.5*t, 0), (2.5, 0), 0, t, NORMAL))


class ContinuityTests(TestCase):
    def acquire(self, enabled=True):
        assessor = ContinuingEncounterAssessor(
            ENCOUNTER_CONFIG, policy_for(continue_overtaking=enabled)
        )
        first = assessor.assess(*vessels(0), RISK, now_s=0)
        self.assertEqual(first.encounter, EncounterType.OVERTAKING)
        assessor.record_committed(vessels(10)[0])
        return assessor

    def test_default_still_requests_review(self):
        self.assertTrue(self.acquire(False).assess(*vessels(10), NOMINAL, now_s=10).review_required)

    def test_nominal_is_not_release(self):
        assessor = self.acquire()
        role = assessor.assess(*vessels(10), NOMINAL, now_s=10)
        self.assertFalse(role.review_required)
        self.assertTrue(role.retained_overtaking_duty)
        self.assertEqual(role.own_responsibility, Responsibility.GIVE_WAY)
        self.assertEqual(role.risk, RiskEvidence.NOMINAL_CLEAR_ONLY)
        self.assertIsNotNone(assessor.active_duty("A", "B"))

    def test_doubt_and_jump_still_require_review(self):
        own, peer = vessels(10)
        for context, target in (
            (replace(RISK, risk=RiskEvidence.DOUBT), peer),
            (NOMINAL, replace(peer, position_m=(250, 0))),
            (NOMINAL, replace(peer, observed_at_s=9)),
        ):
            assessor = self.acquire()
            self.assertTrue(assessor.assess(own, target, context, now_s=10).review_required)
            self.assertIsNotNone(assessor.active_duty("A", "B"))

    def test_same_own_stern_sector_boundary_does_not_release(self):
        assessor = ContinuingEncounterAssessor(
            ENCOUNTER_CONFIG, policy_for(continue_overtaking=True)
        )
        own, peer = vessels(0)
        initial = replace(own, position_m=(-24.24, -10))
        first = assessor.assess(initial, replace(peer, position_m=(0, 0)), RISK, now_s=0)
        self.assertFalse(first.review_required)
        own, peer = vessels(10)
        own = replace(own, position_m=(20.76, -10))
        peer = replace(peer, position_m=(25, 0))
        assessor.record_committed(own)
        role = assessor.assess(own, peer, NOMINAL, now_s=10)
        self.assertEqual(role.continuation.instantaneous_reason,
                         "rule13_c_conservative_own_overtaking_assumption")
        self.assertFalse(role.review_required)
        self.assertTrue(role.retained_overtaking_duty)
        self.assertEqual(role.own_responsibility, Responsibility.GIVE_WAY)
        cold = ContinuingEncounterAssessor(ENCOUNTER_CONFIG, policy_for(continue_overtaking=True))
        self.assertTrue(cold.assess(own, peer, RISK, now_s=10).review_required)

    def test_cold_nominal_does_not_start_continuation(self):
        assessor = ContinuingEncounterAssessor(
            ENCOUNTER_CONFIG, policy_for(continue_overtaking=True)
        )
        self.assertTrue(assessor.assess(*vessels(0), NOMINAL, now_s=0).review_required)
        self.assertFalse(assessor.has_episode("A", "B"))


class ScenarioTests(TestCase):
    def test_branches_anchor_and_coast(self):
        states = tuple(DomainState(t, (2*t, 0), (2, 0), 0, None, 12, radians(12))
                       for t in (0, 10, 20))
        path = VesselPath("B", 0, None, states)
        left, right, slow = alternatives(path, trials.ENVELOPE)
        for branch in (left, right, slow):
            self.assertEqual(branch.states[0], states[0])
            self.assertEqual(branch.states[1].ground_velocity_mps,
                             branch.states[2].ground_velocity_mps)
            self.assertEqual(branch.states[2].position_error_bound_m, 12)
        self.assertAlmostEqual(left.states[-1].position_m[1], -right.states[-1].position_m[1])
        self.assertAlmostEqual(slow.states[-1].position_m[0], 34)
        with self.assertRaises(ValueError):
            replace(trials.ENVELOPE, ramp_s=0)

    def test_observer_needs_two_opening_fixes(self):
        a, b = fleet.pair(*fleet.cases()["overtaking"])
        sense = trials.observer(a)

        def check(t, x, speed=2.5):
            target = TruthPose("B", t, (x, 0), (speed, 0), 0, b.setup.domain.hull, NORMAL)
            return sense(t, a.setup.initial, (target,)).clearance

        self.assertFalse(check(0, 140))
        self.assertFalse(check(10, -200))
        self.assertFalse(check(30, -180))
        self.assertFalse(check(40, -160, 5))
        self.assertFalse(check(50, -140))
        self.assertTrue(check(60, -120))
