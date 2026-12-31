from dataclasses import replace
from unittest import TestCase
from unittest.mock import patch

from scripts.run_p511_mixed_fleet import CONFIG, cases, pair
from shipnav.local_planner.trajectory_planner import PlanStatus
from shipnav.simulation.closed_loop_colav import SimulationStatus
from shipnav.simulation.reciprocal_colav import (
    _decide,
    _decisions_event,
    _initialize,
    run_reciprocal_colav,
)
from shipnav.simulation.scenario_mpc import negotiate


class ScenarioTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = replace(CONFIG, max_cycles=1)
        cls.specs = pair(*cases()["crossing"], cfg=cls.cfg)
        cls.agents = tuple(map(_initialize, cls.specs))
        poses = tuple(a.pose(0) for a in cls.agents)
        cls.local = {a.id: _decide(a, poses, 0) for a in cls.agents}

    def test_independent_gate_preserved(self):
        self.assertFalse(self.cfg.cooperative_mpc)
        failure = _decisions_event(self.agents, self.local, 0)
        self.assertEqual(failure[0], SimulationStatus.NO_ELIGIBLE)
        with self.assertRaises(ValueError):
            replace(self.cfg, cooperative_mpc="yes")

    def test_bilateral_and_auditable(self):
        joint = negotiate(self.agents, self.local, 0, 10)
        self.assertEqual(joint["B"].plan.status, PlanStatus.NO_ELIGIBLE)
        self.assertIsNone(self.local["B"].chosen)
        self.assertIsNone(_decisions_event(self.agents, joint, 0))
        self.assertEqual(len(set(joint["A"].contract.offers)), 2)
        joint["A"] = self.local["A"]
        self.assertEqual(_decisions_event(self.agents, joint, 0)[1].reason,
                         "inconsistent_contract")

    def test_single_offer_or_missing_evidence(self):
        a = self.local["A"]
        one = replace(a, plan=replace(a.plan, candidates=(a.chosen,)))
        for changed in (one, replace(a, complete=False), replace(a, pending_without_duty=True)):
            self.assertIsNone(negotiate(self.agents, self.local | {"A": changed}, 0, 10))

    def test_prefix_veto(self):
        with patch("shipnav.simulation.scenario_mpc._prefix_ok", return_value=False):
            self.assertIsNone(negotiate(self.agents, self.local, 0, 10))

    def test_unknown_joint_screen_veto(self):
        with patch("shipnav.simulation.scenario_mpc._joint_screen") as screen:
            screen.return_value.status = "unknown"
            self.assertIsNone(negotiate(self.agents, self.local, 0, 10))
            self.assertTrue(screen.called)

    def test_reverse_order_and_atomic_monitor(self):
        cfg = replace(self.cfg, cooperative_mpc=True)
        result = run_reciprocal_colav(self.specs[::-1], cfg)
        self.assertEqual(result.end_s, 10)
        self.assertEqual(result.cycles[0].agents[0].contract.give_way_id, "A")
        self.assertTrue(all(len(agent.executed) == 11 for agent in result.agents))
        self.assertGreater(result.minimum_truth_gap_m, cfg.minimum_truth_hull_gap_m)
