"""Straight-corridor geometry, coverage intersection and MMG regression checks."""

from dataclasses import replace
from pathlib import Path
from unittest import TestCase

from scripts.run_p54_trajectory_benchmark import evaluate, fixture
from scripts.run_p59_corridor import corridor_pair
from shipnav.local_planner.trajectory_planner import GateStatus, StraightCorridor

ROOT = Path(__file__).resolve().parents[1]


class CorridorTests(TestCase):
    def test_asymmetric_banks_follow_axis(self):
        c = StraightCorridor((10, 10), (10, 110), 8, 16)
        self.assertEqual(c.margin_m([(4, 50)], 1), 1)
        self.assertEqual(c.margin_m([(23, 50)], 1), 2)
        self.assertEqual(c.margin_m([(10, 50), (26, 70)], 1), -1)
        reverse = StraightCorridor(c.end_m, c.start_m, 16, 8)
        self.assertEqual(reverse.margin_m([(4, 50)], 1), 1)

    def test_oblique_projection_and_end_caps(self):
        c = StraightCorridor((0, 0), (60, 80), 20, 30)
        self.assertAlmostEqual(c.margin_m([(22, 46)], 2), 8)
        self.assertAlmostEqual(c.margin_m([(3, 4), (57, 76)], 5), 0)
        self.assertLess(c.margin_m([(61, 81)], 0), 0)

    def test_invalid_geometry_or_evidence(self):
        for end, width in (((0, 0), 1), ((1, 0), 0), ((float("inf"), 1), 1)):
            with self.assertRaises(ValueError):
                StraightCorridor((0, 0), end, width, 1)
        c = StraightCorridor((0, 0), (100, 0), 10, 10)
        for points, radius in (([], 1), ([(1, 2)], -1), ([(1, float("nan"))], 0)):
            with self.assertRaises(ValueError):
                c.margin_m(points, radius)

    def test_padded_contact_blocks_and_wider_corridor_preserves_chart(self):
        args = fixture(ROOT, horizon_s=20)
        water = args["water"]
        radius = (args["domain"].hull.bounding_radius_m + water.additional_clearance_m
                  + args["rollout_config"].position_error_bound_m)
        c = StraightCorridor((-100, 0), (500, 0), radius, 100)
        args["water"] = replace(water, corridor=c)
        gate = evaluate(args).candidates[0].static_gate
        self.assertEqual(gate.status, GateStatus.BLOCK)
        self.assertEqual(gate.reason, "padded_hull_outside_corridor")
        args["water"] = replace(water, corridor=replace(c, left_m=radius+1))
        self.assertEqual(evaluate(args).candidates[0].static_gate.status, GateStatus.PASS)
        args["water"] = replace(args["water"], raw_box_m=(-100, -100, 60, 100))
        self.assertEqual(evaluate(args).candidates[0].static_gate.reason,
                         "hull_padding_outside_raw_water_box")

    def test_refinement_preserves_action_set_and_limits(self):
        coarse, _ = corridor_pair(ROOT, 200)
        refined, _ = corridor_pair(ROOT, 200, (-10, -20))
        old = coarse.setup.rollout_config
        new = refined.setup.rollout_config
        self.assertTrue(set(old.heading_offsets_rad) < set(new.heading_offsets_rad))
        self.assertEqual(old, replace(new, heading_offsets_rad=old.heading_offsets_rad))
        self.assertEqual(coarse.setup.limits, refined.setup.limits)
        self.assertEqual(coarse.setup.rule_config, refined.setup.rule_config)
        with self.assertRaises(ValueError):
            corridor_pair(ROOT, 200, (-10, -20, -30))
