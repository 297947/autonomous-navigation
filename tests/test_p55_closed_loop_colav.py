"""Offline P5.5 closed-loop and fail-closed integration regressions."""

import math
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from scripts.run_p55_closed_loop_benchmark import config_for, run, sensor_for, setup_for, vessel
from shipnav.simulation.closed_loop_colav import (
    Phase,
    ScriptedVessel,
    SimulationStatus,
    TruthLeg,
)

ROOT = Path(__file__).resolve().parents[1]


class ClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.long = setup_for(ROOT)
        cls.short = setup_for(ROOT, horizon=20)
        cls.head = vessel("head", (720, 0), (-4.5, 0), math.pi)
        cls.distant = vessel("distant", (1000, 300), (5, 0), 0)
        cls.clear_sensor = sensor_for(independently_clear=("distant",))

    def test_no_traffic_replans_at_exact_prefix_boundaries(self):
        r = run(self.short, config_for(5, 4))
        self.assertEqual(r.status, SimulationStatus.BUDGET_COMPLETE)
        self.assertEqual([c.start_s for c in r.cycles], [0, 5, 10, 15])
        self.assertEqual([p.time_s for p in r.executed], list(range(21)))
        self.assertTrue(all(c.committed_steps == 5 for c in r.cycles))
        self.assertGreater(r.final_along_route_m, 80)
        self.assertLess(r.final_cross_track_m, 1e-6)
        self.assertIsNone(r.minimum_truth_hull_gap_bound_m)

    def test_deterministic_repeat(self):
        config = config_for(5, 2)
        self.assertEqual(run(self.short, config), run(self.short, config))

    def test_freshwater_profile(self):
        setup = setup_for(ROOT, horizon=20, water_domain="freshwater", h_over_t=1.5)
        r = run(setup, config_for(5, 2))
        self.assertEqual(r.profile_id, "fresh_fixture")
        self.assertEqual(r.status, SimulationStatus.BUDGET_COMPLETE)
        self.assertNotEqual(setup.profile, self.short.profile)

    def test_two_independently_clear_contacts_replan(self):
        other = vessel("other", (1100, -300), (5, 0), 0)
        r = run(self.short, config_for(5, 3), (self.distant, other),
                sensor_for(independently_clear=("distant", "other")))
        self.assertEqual(r.status, SimulationStatus.BUDGET_COMPLETE)
        self.assertEqual(len(r.executed), 16)
        self.assertTrue(all(len(c.tracks) == 2 for c in r.cycles))
        self.assertTrue(all(t.ingest == "accepted" for c in r.cycles for t in c.tracks))
        self.assertGreater(r.minimum_truth_hull_gap_bound_m, 0)

    def test_short_prefix_reclassification_does_not_reuse_old_plan(self):
        r = run(self.long, config_for(30, 4), (self.head,))
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(r.executed[-1].time_s, 30)
        self.assertEqual(r.cycles[-1].committed_steps, 0)
        self.assertIsNone(r.cycles[-1].selected_candidate_id)
        self.assertEqual(r.pending_clearance_ids, ("head",))

    def test_explicit_clearance_and_stable_rejoin(self):
        r = run(self.long, config_for(90, 15, recovery_execution_steps=15),
                (self.head,), sensor_for(clear_at={"head": 90}))
        self.assertEqual(r.status, SimulationStatus.ROUTE_REJOINED)
        self.assertEqual(r.cycles[0].phase, Phase.AVOIDING)
        self.assertEqual(r.cycles[1].phase, Phase.RECOVERING)
        self.assertTrue(r.cycles[1].clearance[0].accepted)
        self.assertEqual(r.phase, Phase.REJOINED)
        self.assertEqual(r.pending_clearance_ids, ())
        self.assertTrue(all(c.cross_track_m <= 15 and c.course_error_rad <= math.radians(8)
                            for c in r.cycles[-2:]))
        self.assertGreater(r.minimum_truth_hull_gap_bound_m, 0)

    def test_no_risk_alone_does_not_clear_pending(self):
        sensor = sensor_for(clear_at={"head": 90})

        def omit_confirmation(now, own, poses):
            return replace(sensor(now, own, poses), clearance=())
        r = run(self.long, config_for(90, 3), (self.head,), omit_confirmation)
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(r.executed[-1].time_s, 90)
        self.assertEqual(r.pending_clearance_ids, ("head",))

    def test_stale_clearance_rejected(self):
        sensor = sensor_for(clear_at={"head": 90})

        def stale_confirmation(now, own, poses):
            snap = sensor(now, own, poses)
            return replace(snap, clearance=tuple(replace(c, assessed_at_s=now-1)
                                                 for c in snap.clearance))
        r = run(self.long, config_for(90, 3), (self.head,), stale_confirmation)
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertFalse(r.cycles[-1].clearance[0].accepted)
        self.assertEqual(r.executed[-1].time_s, 90)

    def test_overtaking_latch_preserved_if_not_ahead(self):
        slow = vessel("slow", (230, 0), (0.8, 0), 0)
        r = run(self.long, config_for(90, 3), (slow,), sensor_for(clear_at={"slow": 90}))
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(r.active_overtaking_ids, ("slow",))
        self.assertEqual(r.pending_clearance_ids, ("slow",))
        self.assertEqual(r.cycles[-1].clearance[0].reason, "overtaker_not_demonstrably_ahead")

    def test_actual_overtaking_release_with_independent_confirmation(self):
        slow = vessel("slow", (180, 0), (0.8, 0), 0)
        r = run(self.long, config_for(90, 15, recovery_execution_steps=15), (slow,),
                sensor_for(clear_at={"slow": 90}))
        self.assertEqual(r.status, SimulationStatus.ROUTE_REJOINED)
        self.assertTrue(r.cycles[1].clearance[0].accepted)
        self.assertEqual(r.active_overtaking_ids, ())
        self.assertEqual(r.pending_clearance_ids, ())

    def test_multiple_active_targets_are_reviewed(self):
        other = vessel("other", (760, 15), (-4.5, 0), math.pi)
        r = run(self.long, config_for(30, 2), (self.head, other))
        self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
        self.assertEqual(len(r.executed), 1)
        self.assertEqual(set(r.pending_clearance_ids), {"head", "other"})

    def test_missing_and_stale_contact_not_reused(self):
        for fault in ("missing_at", "stale_at"):
            with self.subTest(fault=fault):
                sensor = sensor_for(independently_clear=("distant",),
                                    **{fault: {5: ("distant",)}})
                r = run(self.short, config_for(5, 3), (self.distant,), sensor)
                self.assertEqual(r.status, SimulationStatus.REVIEW_HALT)
                self.assertEqual(r.executed[-1].time_s, 5)
                self.assertEqual(r.cycles[-1].committed_steps, 0)

    def test_target_turn_between_sample_nodes_halts(self):
        target = vessel("turn", (1000, 300), (5, 0), 0,
                        turns=(TruthLeg(2.5, (0, 5), math.pi/2),))
        self.assertEqual(target.at(2.5).position_m, (1012.5, 300))
        r = run(self.short, config_for(5, 3), (target,),
                sensor_for(independently_clear=("turn",)))
        self.assertEqual(r.status, SimulationStatus.MONITOR_HALT)
        self.assertEqual(r.executed[-1].time_s, 2)
        self.assertEqual(r.cycles[-1].monitor.time_s, 2.5)
        self.assertEqual(r.reason, "target_heading_bound_exceeded")

    def test_position_residual_halts_before_first_commit(self):
        r = run(self.short, config_for(5, 3), (self.distant,),
                sensor_for(independently_clear=("distant",), biased_at={0: ("distant",)}))
        self.assertEqual(r.status, SimulationStatus.MONITOR_HALT)
        self.assertEqual(len(r.executed), 1)
        self.assertEqual(r.reason, "target_prediction_bound_exceeded")
        self.assertAlmostEqual(r.cycles[-1].monitor.prediction_error_m, 20)

    def test_circular_hull_monitor_is_conservative(self):
        slow = vessel("slow", (150, 0), (0.8, 0), 0)
        r = run(self.long, config_for(90, 3), (slow,))
        self.assertEqual(r.status, SimulationStatus.MONITOR_HALT)
        self.assertEqual(r.reason, "truth_circular_hull_not_separated")
        self.assertGreater(r.minimum_truth_hull_gap_bound_m, 0)
        self.assertLessEqual(r.cycles[-1].monitor.attempted_hull_gap_bound_m, 0)
        self.assertEqual(r.active_overtaking_ids, ("slow",))

    def test_initial_overlap_has_no_preferred_candidate(self):
        close = vessel("close", (12, 0), (-4.5, 0), math.pi)
        r = run(self.long, config_for(30, 3), (close,))
        self.assertEqual(r.status, SimulationStatus.NO_ELIGIBLE)
        self.assertEqual(len(r.executed), 1)

    def test_replay_failure_no_commit(self):
        with patch("shipnav.simulation.closed_loop_colav.create_dynamics_model") as factory:
            factory.return_value.step.side_effect = RuntimeError("synthetic replay fault")
            r = run(self.short, config_for(5, 2))
        self.assertEqual(r.status, SimulationStatus.REPLAY_HALT)
        self.assertEqual(len(r.executed), 1)
        self.assertEqual(r.cycles[0].committed_steps, 0)

    def test_invalid_scope_and_grid_and_duplicate_world_ids(self):
        with self.assertRaises(ValueError):
            replace(self.short, zero_current_no_wind=False)
        with self.assertRaises(ValueError):
            run(self.short, config_for(20, 2))
        with self.assertRaises(ValueError):
            run(self.short, config_for(5, 2, recovery_execution_steps=20))
        with self.assertRaises(ValueError):
            run(self.short, config_for(5, 2), (self.distant, self.distant))
        with self.assertRaises(ValueError):
            ScriptedVessel("bad", (0, 0), self.distant.hull, (), self.distant.status)
