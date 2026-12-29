"""Deterministic synchronized fleet contract, not sea-trial validation."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from scripts.run_p57_reciprocal_colav_benchmark import (
    fleet_sensor,
    head_pair,
    parallel_fleet,
)
from shipnav.local_planner.colregs import EncounterType, Responsibility
from shipnav.local_planner.trajectory_planner import CandidateStatus, PlanStatus
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.simulation.closed_loop_colav import SimulationStatus
from shipnav.simulation.reciprocal_colav import (
    FleetConfig,
    _decisions_event,
    run_reciprocal_colav,
)

ROOT = Path(__file__).resolve().parents[1]


class ReciprocalTests(TestCase):
    def assert_synchronized(self, result):
        times = [tuple(p.time_s for p in a.executed) for a in result.agents]
        self.assertTrue(all(t == times[0] for t in times))
        self.assertEqual(times[0][-1], result.end_s)
        self.assertEqual(len(times[0])-1, sum(c.committed_steps for c in result.cycles))

    def test_head_on_both_act_and_keep_own_duties(self):
        specs = head_pair(ROOT, 5, 4, heterogeneous=True)
        self.assertNotEqual(specs[0].setup.profile.backend, specs[1].setup.profile.backend)
        result = run_reciprocal_colav(specs, FleetConfig(5, 4, 2, 10))
        self.assertEqual(result.status, SimulationStatus.BUDGET_COMPLETE)
        self.assert_synchronized(result)
        self.assertEqual(result.end_s, 20)
        for a in result.agents:
            self.assertTrue(any(abs(p.actuators.rudder_rad) > 0 for p in a.executed))
            self.assertGreater(a.final_cross_track_m, 0)
            self.assertEqual(len(a.pending_ids), 1)
        for a in result.cycles[0].agents:
            self.assertEqual(a.encounters[0][1:], ("head_on", "mutual_head_on"))

    def test_order_invariance_and_present_only_observations(self):
        specs = parallel_fleet(ROOT, count=3)
        seen = []

        def instrument(spec):
            def sense(now, own, poses):
                seen.append((spec.setup.own_id, now, tuple(p.vessel_id for p in poses)))
                self.assertTrue(all(p.time_s == now for p in poses))
                self.assertNotIn(spec.setup.own_id, [p.vessel_id for p in poses])
                return spec.sensor(now, own, poses)
            return replace(spec, sensor=sense)

        observed = tuple(instrument(s) for s in specs)
        cfg = FleetConfig(5, 2, 3, 10)
        result = run_reciprocal_colav(observed, cfg)
        self.assertEqual(result, run_reciprocal_colav(tuple(reversed(specs)), cfg))
        self.assertEqual(result.status, SimulationStatus.BUDGET_COMPLETE)
        self.assert_synchronized(result)
        self.assertEqual(len(seen), 6)
        self.assertEqual([x[1] for x in seen], [0]*3+[5]*3)

    def test_missing_peer_halts_entire_fleet(self):
        sensor = fleet_sensor(independently_clear=("A",), missing_at={5: ("A",)})
        result = run_reciprocal_colav(
            parallel_fleet(ROOT, sensors={"B": sensor}), FleetConfig(5, 2, 2, 10)
        )
        self.assertEqual(result.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(result.end_s, 5)
        self.assertEqual(result.event.vessel_id, "B")
        self.assert_synchronized(result)

    def test_heading_residual_halt_does_not_commit_rejected_epoch(self):
        result = run_reciprocal_colav(head_pair(ROOT, 10, 4), FleetConfig(10, 4, 2, 10))
        self.assertEqual(result.status, SimulationStatus.MONITOR_HALT)
        self.assertEqual(result.event.reason, "peer_heading_bound_exceeded")
        self.assertEqual(result.event.time_s, result.end_s+1)
        self.assert_synchronized(result)

    def test_initial_overlap_prevents_any_execution(self):
        result = run_reciprocal_colav(
            head_pair(ROOT, 5, 4, separation=40), FleetConfig(5, 4, 2, 10)
        )
        self.assertEqual(result.event.reason, "initial_fleet_truth_hull_margin_failed")
        self.assertEqual(result.end_s, 0)
        self.assertEqual(result.cycles, ())
        self.assert_synchronized(result)

    def test_second_replay_failure_is_atomic(self):
        specs = parallel_fleet(ROOT)
        model = create_dynamics_model(specs[0].setup.profile)

        def fail(*args):
            raise RuntimeError("fixture failure")

        with patch("shipnav.simulation.reciprocal_colav.create_dynamics_model",
                   side_effect=[model, SimpleNamespace(step=fail)]):
            result = run_reciprocal_colav(specs, FleetConfig(5, 2, 2, 10))
        self.assertEqual(result.status, SimulationStatus.REPLAY_HALT)
        self.assertEqual(result.event.vessel_id, "B")
        self.assertEqual(result.end_s, 0)
        self.assert_synchronized(result)

    def test_independent_actual_dynamic_gate_is_atomic(self):
        with patch("shipnav.simulation.reciprocal_colav.screen_dynamic_domains",
                   return_value=(SimpleNamespace(status="conflict", target_id="B"),)):
            result = run_reciprocal_colav(
                parallel_fleet(ROOT), FleetConfig(5, 2, 2, 10)
            )
        self.assertEqual(result.event.reason, "actual_directional_domain_gate_failed")
        self.assertEqual(result.end_s, 0)
        self.assert_synchronized(result)

    def test_inconsistent_encounter_types_even_with_complementary_roles(self):
        a, b = SimpleNamespace(id="A"), SimpleNamespace(id="B")

        def decision(target, encounter, role):
            assessment = SimpleNamespace(target_id=target, encounter=encounter,
                                         own_responsibility=role)
            plan = SimpleNamespace(status=PlanStatus.RANKED,
                                   encounters=SimpleNamespace(assessments=(assessment,)))
            return SimpleNamespace(complete=True, pending_without_duty=False, plan=plan,
                                   chosen=SimpleNamespace(status=CandidateStatus.ELIGIBLE))

        decisions = {
            "A": decision("B", EncounterType.OVERTAKING, Responsibility.GIVE_WAY),
            "B": decision("A", EncounterType.CROSSING_STAND_ON, Responsibility.STAND_ON),
        }
        status, event = _decisions_event((a, b), decisions, 0)
        self.assertEqual(status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(event.reason, "bilateral_responsibility_disagreement")

    def test_inconsistent_roster_and_water_rejected(self):
        a, b = parallel_fleet(ROOT)
        _, fresh = parallel_fleet(ROOT, water_domain="freshwater", h_over_t=1.5)
        cfg = FleetConfig(5, 2, 2, 10)
        for roster in ((a, a), (a, fresh),
                       (a, replace(b, config=replace(b.config, execution_steps=4)))):
            with self.assertRaises(ValueError):
                run_reciprocal_colav(roster, cfg)
