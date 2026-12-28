"""P5.6 continuity, action deadline, joint gate and closed-loop regressions."""

import unittest
from dataclasses import replace
from math import cos, pi, radians, sin
from pathlib import Path

from scripts.run_p54_trajectory_benchmark import ENCOUNTER_CONFIG, NORMAL, SCOPE, VISIBILITY
from scripts.run_p55_closed_loop_benchmark import config_for, run, sensor_for, setup_for, vessel
from scripts.run_p56_joint_colav_benchmark import (
    changed_observation,
    config_p56,
    missing_confirmation,
    policy_for,
)
from shipnav.local_planner.colregs import (
    EncounterType,
    EncounterVessel,
    NavigationContext,
    Responsibility,
    RiskEvidence,
    StandOnStage,
)
from shipnav.local_planner.encounter_continuity import ContinuingEncounterAssessor
from shipnav.local_planner.trajectory_planner import (
    Actuators,
    GateStatus,
    JointPlanningMode,
    RolloutPoint,
    _rule_gate,
)
from shipnav.schemas.navigation import ShipState
from shipnav.simulation.closed_loop_colav import Phase, SimulationStatus

ROOT = Path(__file__).resolve().parents[1]
POTENTIAL = NavigationContext(SCOPE, VISIBILITY, RiskEvidence.POTENTIAL, StandOnStage.INITIAL)
NOMINAL = replace(POTENTIAL, risk=RiskEvidence.NOMINAL_CLEAR_ONLY)


def own(t=0, course=0, speed=4.5):
    return EncounterVessel("own", (4*t, -0.4*t), (speed*cos(course), speed*sin(course)),
                           course, t, NORMAL)


def target(t=0, *, position=None, heading=pi, speed=4.5):
    return EncounterVessel("head", position or (720-4.5*t, 0),
                           (speed*cos(heading), speed*sin(heading)), heading, t, NORMAL)


def point(t, course, speed=4.5):
    state = ShipState(x_m=4*t, y_m=0, heading_rad=course, surge_mps=speed)
    return RolloutPoint(t, state, (speed*cos(course), speed*sin(course)), Actuators(0, 1))


class EpisodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.setup = setup_for(ROOT)

    def assessor(self, **overrides):
        return ContinuingEncounterAssessor(ENCOUNTER_CONFIG, policy_for(**overrides))

    def acquire(self, assessor):
        a = assessor.assess(own(), target(), POTENTIAL, now_s=0)
        self.assertEqual(a.encounter, EncounterType.HEAD_ON)
        self.assertFalse(a.review_required)
        self.assertEqual(a.continuation.acquired_at_s, 0)
        self.assertFalse(a.continuation.retained)
        return a

    def test_anchor_and_raw_instantaneous_are_both_retained(self):
        assessor = self.assessor()
        self.acquire(assessor)
        committed = own(30, radians(-20))
        assessor.record_committed(committed)
        a = assessor.assess(committed, target(30), NOMINAL, now_s=30)
        self.assertEqual(a.encounter, EncounterType.HEAD_ON)
        self.assertEqual(a.continuation.instantaneous_encounter, EncounterType.UNCLASSIFIED)
        self.assertEqual(a.risk, RiskEvidence.NOMINAL_CLEAR_ONLY)
        self.assertTrue(a.continuation.retained)
        self.assertEqual(a.continuation.reference_heading_rad, 0)
        self.assertEqual([m.time_s for m in a.continuation.committed_motion], [0, 30])
        self.assertEqual(assessor.reference_heading("own"), 0)

    def test_nominal_only_cannot_acquire_new_episode(self):
        assessor = self.assessor()
        a = assessor.assess(own(), target(), NOMINAL, now_s=0)
        self.assertTrue(a.review_required)
        self.assertFalse(assessor.has_episode("own", "head"))

    def test_uncommitted_state_never_continues(self):
        assessor = self.assessor()
        self.acquire(assessor)
        a = assessor.assess(own(30, radians(-20)), target(30), NOMINAL, now_s=30)
        self.assertTrue(a.review_required)
        self.assertEqual(a.own_responsibility, Responsibility.UNRESOLVED)
        self.assertIn("exact_committed_own_state", a.reason)
        self.assertTrue(assessor.has_episode("own", "head"))

    def test_target_motion_and_position_change_requires_review(self):
        for changed, reason in (
            (target(30, heading=pi-radians(12)), "target_motion_changed"),
            (target(30, position=(605, 0)), "target_position_innovation"),
        ):
            with self.subTest(reason=reason):
                assessor = self.assessor()
                self.acquire(assessor)
                committed = own(30, radians(-20))
                assessor.record_committed(committed)
                a = assessor.assess(committed, changed, NOMINAL, now_s=30)
                self.assertTrue(a.review_required)
                self.assertIn(reason, a.reason)

    def test_possible_new_rule13_not_overridden(self):
        assessor = self.assessor()
        self.acquire(assessor)
        committed = own(30)
        assessor.record_committed(committed)
        changed = target(30, heading=0, speed=2)
        a = assessor.assess(committed, changed, POTENTIAL, now_s=30)
        self.assertTrue(a.review_required)
        self.assertEqual(a.continuation.instantaneous_encounter, EncounterType.OVERTAKING)
        self.assertIsNone(assessor.active_duty("own", "head"))
        self.assertTrue(assessor.has_episode("own", "head"))

    def test_doubt_does_not_become_permission_to_continue(self):
        assessor = self.assessor()
        self.acquire(assessor)
        committed = own(5, radians(-8))
        assessor.record_committed(committed)
        doubt = replace(POTENTIAL, risk=RiskEvidence.DOUBT)
        a = assessor.assess(committed, target(5), doubt, now_s=5)
        self.assertTrue(a.review_required)
        self.assertEqual(a.own_responsibility, Responsibility.UNRESOLVED)

    def test_same_time_target_change_rejected(self):
        assessor = self.assessor()
        self.acquire(assessor)
        a = assessor.assess(own(), target(position=(721, 0)), POTENTIAL, now_s=0)
        self.assertTrue(a.review_required)
        self.assertEqual(a.reason, "same_timestamp_target_observation_changed")

    def test_missing_active_episode_stays_unresolved(self):
        assessor = self.assessor()
        self.acquire(assessor)
        committed = own(5, radians(-8))
        assessor.record_committed(committed)
        multi = assessor.assess_all(committed, (), now_s=5)
        self.assertTrue(multi.requires_joint_review)
        self.assertEqual(multi.unobserved_continuation_targets, ("head",))
        a = assessor.assess(committed, target(5), NOMINAL, now_s=5)
        self.assertTrue(a.review_required)
        self.assertEqual(a.reason, "missing_episode_target_requires_review")

    def test_expiry_and_sample_budget(self):
        assessor = self.assessor(max_episode_age_s=5)
        self.acquire(assessor)
        self.assertEqual(assessor.committed_motion_reason(own(6)),
                         "episode_or_observation_gap_budget_exceeded")
        assessor = self.assessor(max_committed_samples=2)
        self.acquire(assessor)
        assessor.record_committed(own(1))
        self.assertEqual(assessor.committed_motion_reason(own(2)),
                         "committed_motion_history_invalid_or_exhausted")

    def test_early_action_deadline_not_reset(self):
        assessor = self.assessor(max_observation_gap_s=80)
        self.acquire(assessor)
        assessor.record_committed(own(50))
        a = assessor.assess(own(50), target(50), POTENTIAL, now_s=50)
        gate = _rule_gate(a, (point(50, 0), point(60, radians(-20))),
                          None, self.setup.rule_config)
        self.assertEqual(gate.result.status, GateStatus.BLOCK)
        self.assertEqual(gate.result.reason, "episode_action_deadline_not_met")

    def test_already_executed_turn_does_not_require_another_turn(self):
        assessor = self.assessor()
        self.acquire(assessor)
        course = radians(-20)
        assessor.record_committed(own(30, course))
        a = assessor.assess(own(30, course), target(30), NOMINAL, now_s=30)
        hold = _rule_gate(a, (point(30, course), point(40, course)),
                          None, self.setup.rule_config)
        undo = _rule_gate(a, (point(30, course), point(40, 0)),
                          None, self.setup.rule_config)
        self.assertEqual(hold.result.status, GateStatus.PASS)
        self.assertEqual(undo.result.reason, "episode_starboard_action_undone")

    def test_stand_on_stage_change_not_overridden(self):
        assessor = self.assessor()
        port = EncounterVessel("port", (330, 330), (0, -4.5), -pi/2, 0, NORMAL)
        a = assessor.assess(own(), port, POTENTIAL, now_s=0)
        self.assertEqual(a.own_responsibility, Responsibility.STAND_ON)
        committed = own(5)
        assessor.record_committed(committed)
        port = replace(port, position_m=(330, 307.5), observed_at_s=5)
        stage = replace(POTENTIAL, stand_on_stage=StandOnStage.GIVE_WAY_ACTION_INADEQUATE)
        a = assessor.assess(committed, port, stage, now_s=5)
        self.assertTrue(a.review_required)
        self.assertEqual(a.reason, "stand_on_stage_changed_requires_review")

    def test_clearance_explicit_and_not_automatic(self):
        assessor = self.assessor()
        self.acquire(assessor)
        assessor.record_committed(own(30, radians(-20)))
        context = replace(POTENTIAL, risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK)
        a = assessor.assess(own(30, radians(-20)), target(30), context, now_s=30)
        self.assertEqual(a.own_responsibility, Responsibility.MUTUAL_HEAD_ON)
        with self.assertRaises(ValueError):
            assessor.confirm_past_and_clear("own", "head", assessed_at_s=29)
        self.assertTrue(assessor.confirm_past_and_clear("own", "head", assessed_at_s=30))
        self.assertFalse(assessor.has_episode("own", "head"))


class JointClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.setup = setup_for(ROOT)
        cls.head = vessel("head", (720, 0), (-4.5, 0), pi)
        cls.head2 = vessel("head2", (760, 15), (-4.5, 0), pi)

    def test_short_replanning_rejoins_with_explicit_clearance(self):
        legacy = run(self.setup, config_for(30, 3), (self.head,))
        self.assertEqual(legacy.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(legacy.executed[-1].time_s, 30)
        r = run(self.setup, config_p56(10, 30), (self.head,),
                sensor_for(clear_at={"head": 90}))
        self.assertEqual(r.status, SimulationStatus.ROUTE_REJOINED)
        self.assertEqual(r.pending_clearance_ids, ())
        self.assertGreater(r.minimum_truth_hull_gap_bound_m, 0)
        self.assertTrue(r.cycles[2].continuation_trace[0].retained)
        self.assertEqual(r.cycles[2].continuation_trace[0].episode_start_s, 0)
        self.assertEqual(r.cycles[2].encounters[0][1], "head_on")

    def test_two_active_targets_release_individually(self):
        r = run(self.setup, config_p56(30, 25), (self.head, self.head2),
                sensor_for(clear_at={"head": 90, "head2": 120}))
        self.assertEqual(r.status, SimulationStatus.ROUTE_REJOINED)
        self.assertEqual(r.cycles[0].joint_resolution,
                         "compatible_active_duty_candidate_intersection")
        self.assertEqual({g[0] for g in r.cycles[0].selected_rule_gates}, {"head", "head2"})
        self.assertTrue(all(g[1] == GateStatus.PASS for g in r.cycles[0].selected_rule_gates))
        self.assertEqual({g[0] for g in r.cycles[0].selected_traffic_gates}, {"head", "head2"})
        self.assertEqual(r.cycles[3].start_s, 90)
        self.assertEqual(r.cycles[3].pending_clearance_ids, ("head2",))
        self.assertEqual(r.cycles[3].phase, Phase.AVOIDING)
        self.assertEqual(r.cycles[4].phase, Phase.RECOVERING)
        self.assertGreater(r.minimum_truth_hull_gap_bound_m, 0)

    def test_joint_mode_is_explicit_opt_in(self):
        cfg = config_p56(30, 2, joint_mode=JointPlanningMode.PAIRWISE_REVIEW)
        r = run(self.setup, cfg, (self.head, self.head2))
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(len(r.executed), 1)

    def test_joint_head_on_and_crossing_same_candidate(self):
        cross = vessel("starboard", (330, -330), (0, 4.5), pi/2)
        r = run(self.setup, config_p56(10, 2), (self.head, cross))
        self.assertEqual(r.status, SimulationStatus.BUDGET_COMPLETE)
        self.assertEqual(len(r.executed), 21)
        self.assertEqual(r.cycles[0].joint_resolution,
                         "compatible_active_duty_candidate_intersection")
        self.assertEqual(set(r.pending_clearance_ids), {"head", "starboard"})

    def test_mixed_roles_still_review(self):
        port = vessel("port", (330, 330), (0, -4.5), -pi/2)
        r = run(self.setup, config_p56(10, 2), (self.head, port))
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(len(r.executed), 1)

    def test_joint_with_overtaking_remains_review(self):
        slow = vessel("slow", (230, 0), (0.8, 0), 0)
        r = run(self.setup, config_p56(10, 2), (self.head, slow))
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(r.active_overtaking_ids, ("slow",))
        self.assertEqual(len(r.executed), 1)

    def test_compatible_but_no_candidate_no_fallback(self):
        near = vessel("near", (300, 0), (-4.5, 0), pi)
        r = run(self.setup, config_p56(10, 2), (self.head, near))
        self.assertEqual(r.status, SimulationStatus.NO_ELIGIBLE)
        self.assertEqual(r.cycles[0].ranked_candidate_ids, ())
        self.assertEqual(len(r.executed), 1)

    def test_target_change_and_missing_contact_halt(self):
        for sensor in (changed_observation, sensor_for(missing_at={30: ("head",)})):
            with self.subTest(sensor=sensor):
                r = run(self.setup, config_p56(30, 3), (self.head,), sensor)
                self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
                self.assertEqual(r.executed[-1].time_s, 30)
                self.assertEqual(r.cycles[-1].committed_steps, 0)
                self.assertEqual(r.pending_clearance_ids, ("head",))

    def test_independent_no_risk_without_clearance_stays_avoiding(self):
        r = run(self.setup, config_p56(30, 4), (self.head,), missing_confirmation)
        self.assertEqual(r.status, SimulationStatus.BUDGET_COMPLETE)
        self.assertEqual(r.phase, Phase.AVOIDING)
        self.assertEqual(r.pending_clearance_ids, ("head",))

    def test_history_budget_halts_before_unchecked_commit(self):
        cfg = config_p56(10, 2, continuation_policy=policy_for(max_committed_samples=4))
        r = run(self.setup, cfg, (self.head,))
        self.assertEqual(r.status, SimulationStatus.MONITOR_HALT)
        self.assertEqual(r.reason, "committed_motion_history_invalid_or_exhausted")
        self.assertEqual(r.executed[-1].time_s, 3)
        self.assertEqual(r.cycles[0].monitor.time_s, 4)
