"""P5.8 synthetic monitor scheduling and recovery invariants."""

from dataclasses import replace
from math import radians
from pathlib import Path
from unittest import TestCase

from scripts.run_p57_reciprocal_colav_benchmark import fleet_sensor, head_pair, parallel_fleet
from shipnav.simulation.closed_loop_colav import Phase, SimulationStatus
from shipnav.simulation.reciprocal_colav import (
    FleetConfig,
    _initialize,
    _update_rejoin,
    run_reciprocal_colav,
)

ROOT = Path(__file__).resolve().parents[1]


class AdaptiveReplanTests(TestCase):
    def test_fraction_range(self):
        for fraction in (0, -1, 1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                FleetConfig(10, 4, 2, 10, fraction)

    def test_adaptive_heading_refresh_preserves_limits_and_duties(self):
        result = run_reciprocal_colav(head_pair(ROOT, 10, 4), FleetConfig(10, 4, 2, 10, 0.6))
        self.assertEqual(result.status, SimulationStatus.BUDGET_COMPLETE)
        self.assertGreater(result.end_s, 20)
        self.assertTrue(any(c.refresh for c in result.cycles))
        for cycle in result.cycles:
            self.assertLessEqual(cycle.maximum_heading_residual_rad, radians(12)+1e-8)
            if cycle.refresh:
                self.assertEqual(cycle.refresh.reason, "heading_refresh")
                self.assertLess(cycle.committed_steps, 10)
                self.assertGreaterEqual(cycle.refresh.value, 0.6)
            self.assertTrue(all(a.pending_ids for a in cycle.agents))
        self.assertEqual([p.time_s for p in result.agents[0].executed],
                         [p.time_s for p in result.agents[1].executed])

    def test_position_refresh_and_hard_failure(self):
        for bound, status in ((25, SimulationStatus.BUDGET_COMPLETE),
                              (2, SimulationStatus.MONITOR_HALT)):
            sensor = fleet_sensor(independently_clear=("A",), biased_at={0: ("A",)},
                                  position_bound=bound)
            fleet = parallel_fleet(ROOT, sensors={"B": sensor})
            result = run_reciprocal_colav(fleet, FleetConfig(5, 2, 2, 10, 0.6))
            self.assertEqual(result.status, status)
            if bound == 25:
                self.assertEqual(result.cycles[0].refresh.reason, "position_refresh")
                self.assertEqual(result.cycles[0].committed_steps, 1)
                self.assertEqual(result.cycles[1].start_s, 1)
            else:
                self.assertEqual(result.event.reason, "peer_position_bound_exceeded")
                self.assertEqual(result.end_s, 0)
                self.assertIsNone(result.cycles[0].refresh)

    def test_short_prefix_does_not_create_early_rejoin(self):
        agent = _initialize(parallel_fleet(ROOT)[0])
        agent.ever_avoided = True
        agent.spec = replace(agent.spec, config=replace(agent.spec.config, rejoin_cycles=2))
        for _ in range(9):
            _update_rejoin(agent, 5)
        self.assertEqual(agent.phase, Phase.RECOVERING)
        agent.cross_track = 16
        _update_rejoin(agent, 5)
        self.assertEqual(agent.stable_rejoin, 0)
        agent.cross_track = 0
        for _ in range(10):
            _update_rejoin(agent, 5)
        self.assertEqual(agent.phase, Phase.REJOINED)

    def test_missing_contact_on_refresh_halts_both(self):
        a, b = head_pair(ROOT, 10, 4)
        epochs = []

        def drop_on_third_epoch(now, own, poses):
            epochs.append(now)
            snapshot = b.sensor(now, own, poses)
            return replace(snapshot, contacts=()) if len(epochs) == 3 else snapshot

        pair = (a, replace(b, sensor=drop_on_third_epoch))
        result = run_reciprocal_colav(pair, FleetConfig(10, 4, 2, 10, 0.6))
        self.assertEqual(result.status, SimulationStatus.REVIEW_HALT)
        self.assertIsNotNone(result.cycles[1].refresh)
        self.assertEqual(epochs[-1], result.cycles[1].end_s)
        self.assertEqual(result.end_s, epochs[-1])
        self.assertEqual(result.cycles[-1].committed_steps, 0)
        self.assertTrue(all(a.pending_ids for a in result.agents))
