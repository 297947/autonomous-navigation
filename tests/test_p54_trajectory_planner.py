"""Conditional MMG, P5.1--P5.3, chart and rule-filter integration fixtures."""

import importlib.util
import math
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from scripts.run_p54_trajectory_benchmark import ENCOUNTER_CONFIG, contact, evaluate, fixture
from shipnav.local_planner.colregs import (
    EncounterAssessor,
    EncounterType,
    NavigationRegime,
    Responsibility,
    RiskEvidence,
    StandOnStage,
)
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.local_planner.trajectory_planner import (
    Actuators,
    CandidateStatus,
    GateStatus,
    PlanStatus,
    RouteReference,
    StaticWater,
    _validate_rollout,
    plan_local_trajectories,
)
from shipnav.schemas.navigation import PathCandidate, Waypoint2D

ROOT = Path(__file__).resolve().parents[1]


def by_id(plan, candidate_id):
    return next(c for c in plan.candidates if c.intent.candidate_id == candidate_id)


class TrajectoryPlannerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.args = fixture(ROOT)
        cls.head = contact(cls.args, "head", (720, 0), (-4.5, 0), math.pi)
        cls.cross = contact(cls.args, "cross", (330, -330), (0, 4.5), math.pi/2)
        cls.plain = evaluate(cls.args)
        cls.head_plan = evaluate(cls.args, (cls.head,))
        cls.cross_plan = evaluate(cls.args, (cls.cross,))

    def test_real_mmg_rollouts_and_stable_tie_break(self):
        plan = self.plain
        self.assertEqual(plan.status, PlanStatus.RANKED)
        self.assertEqual(len(plan.candidates), 7)
        self.assertEqual(len(plan.ranked_candidate_ids), 7)
        self.assertEqual(plan.preferred_candidate_id, "hold")
        hold = by_id(plan, "hold")
        nominal = by_id(plan, "route_00_00")
        self.assertEqual(hold.rollout, nominal.rollout)
        self.assertAlmostEqual(hold.rollout[-1].state.x_m, 450, places=4)
        self.assertNotEqual(by_id(plan, "route_01_00").rollout[-1].state.y_m, 0)
        self.assertEqual(hold.motion_gate.status, GateStatus.PASS)

    def test_actual_sampled_limits(self):
        limits = self.args["limits"]
        for candidate in self.plain.candidates:
            self.assertEqual(candidate.status, CandidateStatus.ELIGIBLE)
            for a, b in zip(candidate.rollout, candidate.rollout[1:]):
                dt = b.time_s-a.time_s
                self.assertLessEqual(abs(b.actuators.rudder_rad-a.actuators.rudder_rad),
                                     limits.rudder_rate_radps*dt+1e-9)
                self.assertLessEqual(abs(b.actuators.shaft_rps-a.actuators.shaft_rps),
                                     limits.shaft_rate_rps2*dt+1e-9)
                self.assertLessEqual(abs(b.actuators.rudder_rad), limits.rudder_max_rad+1e-9)
                self.assertLessEqual(b.actuators.shaft_rps, limits.shaft_max_rps+1e-9)

    def test_head_on_actual_turn_and_port_rejection(self):
        plan = self.head_plan
        self.assertEqual(plan.status, PlanStatus.RANKED)
        self.assertEqual(plan.encounters.assessments[0].encounter, EncounterType.HEAD_ON)
        self.assertIsNotNone(plan.preferred_candidate_id)
        self.assertEqual(len(plan.ranked_candidate_ids), 2)
        chosen = by_id(plan, plan.preferred_candidate_id)
        self.assertLess(chosen.intent.heading_offset_rad, 0)
        self.assertLess(chosen.rollout[-1].state.y_m, 0)
        self.assertEqual(chosen.traffic[0].status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(by_id(plan, "hold").traffic[0].status, ScreenStatus.POTENTIAL_CONFLICT)
        port = by_id(plan, "route_02_00")
        self.assertEqual(port.traffic[0].status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(port.status, CandidateStatus.BLOCKED)
        self.assertEqual(port.rule_gates[0].result.reason,
                         "initial_port_course_change_head_on_proxy")

    def test_crossing_actual_astern_and_ahead_proxy(self):
        plan = self.cross_plan
        self.assertEqual(plan.encounters.assessments[0].own_responsibility,
                         Responsibility.GIVE_WAY)
        chosen = by_id(plan, plan.preferred_candidate_id)
        self.assertEqual(chosen.rule_gates[0].result.reason, "crossing_astern_proxy")
        ahead = by_id(plan, "route_02_00")
        self.assertEqual(ahead.traffic[0].status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(ahead.rule_gates[0].result.reason,
                         "crossing_ahead_or_near_target_track_proxy")
        self.assertEqual(ahead.status, CandidateStatus.BLOCKED)

    def test_multi_target_all_screened_joint_review(self):
        second = contact(self.args, "second", (760, 15), (-4.5, 0), math.pi)
        plan = evaluate(self.args, (self.head, second))
        self.assertEqual(plan.status, PlanStatus.REVIEW)
        self.assertIsNone(plan.preferred_candidate_id)
        self.assertTrue(plan.encounters.requires_joint_review)
        self.assertTrue(plan.ranked_candidate_ids)
        for cid in plan.ranked_candidate_ids:
            candidate = by_id(plan, cid)
            self.assertEqual(len(candidate.traffic), 2)
            self.assertTrue(all(t.status == ScreenStatus.NO_NOMINAL_CONFLICT
                                for t in candidate.traffic))

    def test_missing_static_water_and_incomplete_snapshot(self):
        for overrides in (dict(water=None), dict(traffic_snapshot_complete=False)):
            plan = evaluate(self.args, **overrides)
            self.assertEqual(plan.status, PlanStatus.REVIEW)
            self.assertIsNone(plan.preferred_candidate_id)
            self.assertFalse(plan.ranked_candidate_ids)

    def test_static_constraint_rejects_otherwise_clear_starboard_rollout(self):
        water = replace(self.args["water"], raw_box_m=(-150, -80, 1800, 450))
        plan = evaluate(self.args, (self.head,), water=water)
        self.assertEqual(plan.status, PlanStatus.NO_ELIGIBLE)
        self.assertIsNone(plan.preferred_candidate_id)
        candidate = by_id(plan, "route_01_00")
        self.assertEqual(candidate.static_gate.status, GateStatus.BLOCK)
        self.assertEqual(candidate.traffic[0].status, ScreenStatus.NO_NOMINAL_CONFLICT)

    def test_no_eligible_never_returns_least_bad(self):
        immediate = contact(self.args, "immediate", (12, 0), (-4.5, 0), math.pi)
        plan = evaluate(self.args, (immediate,))
        self.assertEqual(plan.status, PlanStatus.NO_ELIGIBLE)
        self.assertFalse(plan.ranked_candidate_ids)
        self.assertIsNone(plan.preferred_candidate_id)
        self.assertTrue(all(c.status == CandidateStatus.BLOCKED for c in plan.candidates))

    def test_stand_on_initial_and_escalation_not_fabricated(self):
        stand = contact(self.args, "stand", (330, 330), (0, -4.5), -math.pi/2)
        initial = evaluate(self.args, (stand,))
        self.assertEqual(initial.encounters.assessments[0].own_responsibility,
                         Responsibility.STAND_ON)
        self.assertEqual(by_id(initial, "hold").rule_gates[0].result.status, GateStatus.PASS)
        self.assertEqual(by_id(initial, "route_01_00").rule_gates[0].result.status,
                         GateStatus.BLOCK)
        self.assertIsNone(initial.preferred_candidate_id)
        escalation = replace(stand, context=replace(
            stand.context, stand_on_stage=StandOnStage.GIVE_WAY_ACTION_INADEQUATE))
        plan = evaluate(self.args, (escalation,))
        self.assertEqual(plan.status, PlanStatus.REVIEW)
        self.assertIsNone(plan.preferred_candidate_id)

    def test_overtaking_duty_is_not_released_by_candidate(self):
        slow = contact(self.args, "slow", (230, 0), (2, 0), 0)
        assessor = EncounterAssessor(ENCOUNTER_CONFIG)
        plan = plan_local_trajectories(**self.args, contacts=(slow,), assessor=assessor)
        self.assertEqual(plan.encounters.assessments[0].encounter, EncounterType.OVERTAKING)
        self.assertIsNotNone(assessor.active_duty("own", "slow"))
        self.assertTrue(plan.ranked_candidate_ids)
        absent = plan_local_trajectories(**self.args, contacts=(), assessor=assessor)
        self.assertEqual(absent.encounters.unobserved_latched_overtaking_targets, ("slow",))
        self.assertIsNone(absent.preferred_candidate_id)
        self.assertEqual(absent.status, PlanStatus.REVIEW)

    def test_nominal_clear_is_not_independently_assessed_no_risk(self):
        distant = contact(self.args, "nominal_only", (1000, 300), (5, 0), 0)
        plan = evaluate(self.args, (distant,))
        self.assertEqual(plan.status, PlanStatus.REVIEW)
        self.assertIsNone(plan.preferred_candidate_id)
        good = replace(distant, context=replace(
            distant.context, risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK))
        self.assertEqual(evaluate(self.args, (good,)).status, PlanStatus.RANKED)
        contradictory = replace(self.head, context=replace(
            self.head.context, risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK))
        self.assertEqual(evaluate(self.args, (contradictory,)).encounters.assessments[0].risk,
                         RiskEvidence.POTENTIAL)

    def test_prediction_unknown_and_grid_mismatch(self):
        missing = replace(self.head, path=replace(
            self.head.path, states=self.head.path.states[:-1]))
        plan = evaluate(self.args, (missing,))
        self.assertEqual(plan.status, PlanStatus.REVIEW)
        self.assertTrue(all(c.traffic[0].status == ScreenStatus.UNKNOWN for c in plan.candidates))
        with self.assertRaises(ValueError):
            replace(self.head, path=replace(self.head.path, observed_at_s=-1))

    def test_model_profile_binding_and_scope(self):
        args = self.args
        with self.assertRaises(ValueError):
            evaluate(args, limits=replace(args["limits"], profile_id="other"))
        with self.assertRaises(ValueError):
            evaluate(args, limits=replace(args["limits"], rudder_rate_radps=1))
        with self.assertRaises(ValueError):
            evaluate(args, zero_current_no_wind=False)
        with self.assertRaises(ValueError):
            evaluate(args, current=Actuators(2, args["current"].shaft_rps))
        plan = evaluate(args, navigation_regime=NavigationRegime.NARROW_CHANNEL)
        self.assertEqual(plan.status, PlanStatus.REVIEW)
        self.assertIsNone(plan.preferred_candidate_id)

    def test_revalidate_mutated_rate_and_grid(self):
        p = by_id(self.plain, "hold").rollout
        a = self.args

        def validate(points):
            return _validate_rollout(points, a["initial"], a["current"], a["limits"],
                                     a["rollout_config"], a["domain"], a["condition_id"], 0)

        tampered = (p[0], replace(p[1], actuators=Actuators(0.4, p[1].actuators.shaft_rps)), *p[2:])
        self.assertEqual(validate(tampered).reason, "sampled_actuator_rate_violation")
        tampered = (p[0], replace(p[1], time_s=1.1), *p[2:])
        self.assertEqual(validate(tampered).reason, "invalid_rollout_grid_or_ground_velocity")

    def test_backend_failure_review_and_no_fallback(self):
        with patch("shipnav.local_planner.trajectory_planner.create_dynamics_model",
                   side_effect=ValueError("unsupported backend")):
            plan = evaluate(self.args)
        self.assertEqual(plan.status, PlanStatus.REVIEW)
        self.assertIsNone(plan.preferred_candidate_id)
        self.assertTrue(all(c.status == CandidateStatus.ROLLOUT_FAILED for c in plan.candidates))

    def test_route_adapter_and_recovery_phase(self):
        path = PathCandidate(candidate_id="r", geometric_cost=1500,
                             waypoints=[Waypoint2D(x_m=0, y_m=0), Waypoint2D(x_m=1500, y_m=0)])
        route = RouteReference.from_path_candidate(path)
        config = replace(self.args["rollout_config"], avoidance_hold_s=40)
        plan = evaluate(self.args, route=route, rollout_config=config)
        returned = by_id(plan, "route_01_00")
        original = by_id(self.plain, "route_01_00")
        self.assertNotEqual(returned.rollout[-1].state.y_m, original.rollout[-1].state.y_m)
        self.assertLess(abs(returned.rollout[-1].state.y_m),
                        abs(original.rollout[-1].state.y_m))

    def test_explicit_error_bounds_and_prebuffer_margin(self):
        config = replace(self.args["rollout_config"], position_error_bound_m=None)
        self.assertIsNone(evaluate(self.args, rollout_config=config).preferred_candidate_id)
        d = self.args["domain"]
        water = StaticWater(d.profile_id, d.geometry.loading_id, d.manoeuvre.condition_id,
                            "synthetic insufficient buffer", 2, buffered_geometry=object(),
                            declared_buffer_m=1)
        plan = evaluate(self.args, water=water)
        self.assertEqual(by_id(plan, "hold").static_gate.reason,
                         "supplied_chart_buffer_insufficient")
        self.assertIsNone(plan.preferred_candidate_id)

    @unittest.skipUnless(importlib.util.find_spec("shapely"), "optional Shapely absent")
    def test_chart_polygon_hole_chord_gate(self):
        from shapely.geometry import Polygon

        d = self.args["domain"]
        polygon = Polygon([(-100, -500), (1800, -500), (1800, 500), (-100, 500)],
                          holes=[[(200, -20), (220, -20), (220, 20), (200, 20)]])
        water = StaticWater(d.profile_id, d.geometry.loading_id, d.manoeuvre.condition_id,
                            "synthetic prebuffered chart with hole", 2,
                            buffered_geometry=polygon, declared_buffer_m=60)
        plan = evaluate(self.args, water=water)
        self.assertEqual(by_id(plan, "hold").static_gate.status, GateStatus.BLOCK)


if __name__ == "__main__":
    unittest.main()
