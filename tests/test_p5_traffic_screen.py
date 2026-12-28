import math
import unittest

from pydantic import ValidationError

from shipnav.local_planner.traffic_screen import ScreenStatus, TimedTarget, screen_traffic
from shipnav.schemas.navigation import TargetShipState
from shipnav.schemas.vessel import HullEnvelope, VesselGeometry


def hull(length=20, beam=6, offset=0):
    return HullEnvelope(
        length_overall_m=length, maximum_beam_m=beam, reference_offset_bound_m=offset
    )


def target(tid, x, y, vx, vy, age=0, envelope=None, **kwargs):
    return TimedTarget(
        TargetShipState(
            target_id=tid, x_m=x, y_m=y, velocity_x_mps=vx, velocity_y_mps=vy, **kwargs
        ),
        100 - age, envelope,
    )


def screen(*targets, own=None, position=(0, 0), velocity=(5, 0), horizon=30, clearance=2):
    return screen_traffic(
        own_position_m=position, own_ground_velocity_mps=velocity,
        own_envelope=own or hull(), targets=targets, now_s=100,
        horizon_s=horizon, max_target_age_s=10, additional_clearance_m=clearance,
    )


class TrafficScreenTests(unittest.TestCase):
    def test_head_on_crossing_and_receding_in_same_snapshot(self):
        a, b, c = screen(
            target("head", 100, 0, -5, 0, envelope=hull()),
            target("cross", 50, -50, 0, 5, envelope=hull()),
            target("away", -50, 0, -5, 0, envelope=hull()),
        )
        for report in (a, b):
            self.assertEqual(report.status, ScreenStatus.POTENTIAL_CONFLICT)
            self.assertAlmostEqual(report.window_dcpa_m, 0)
            self.assertAlmostEqual(report.window_tcpa_s, 10)
        self.assertEqual(c.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertLess(c.raw_tcpa_s, 0)
        self.assertEqual(c.window_tcpa_s, 0)
        self.assertAlmostEqual(c.window_dcpa_m, 50)

    def test_times_aligned_and_future_horizon_clamped(self):
        result, = screen(target("old", 150, 0, -5, 0, age=10, envelope=hull()))
        self.assertAlmostEqual(result.range_m, 100)
        self.assertAlmostEqual(result.window_tcpa_s, 10)
        result, = screen(target("far", 1000, 0, -5, 0, envelope=hull()))
        self.assertAlmostEqual(result.raw_tcpa_s, 100)
        self.assertAlmostEqual(result.window_tcpa_s, 30)
        self.assertAlmostEqual(result.window_dcpa_m, 700)

    def test_unknown_stale_future_missing_and_conflicting_dimensions(self):
        reports = screen(
            target("stale", 100, 0, -5, 0, age=11, envelope=hull()),
            target("future", 100, 0, -5, 0, age=-1, envelope=hull()),
            target("missing", 100, 0, -5, 0),
            target("inconsistent", 100, 0, -5, 0, envelope=hull(), length_m=90),
            target("nan", math.nan, 0, -5, 0, envelope=hull()),
        )
        self.assertTrue(all(r.status == ScreenStatus.UNKNOWN for r in reports))
        self.assertEqual(reports[2].reason, "missing_hull_envelope")
        self.assertEqual(reports[3].reason, "inconsistent_hull_envelope")

    def test_same_relative_motion_changes_with_vessel_size(self):
        t = target("passing", 50, 30, 0, 0, envelope=hull())
        small, = screen(t, own=hull())
        large, = screen(t, own=hull(70, 12))
        self.assertEqual(small.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(large.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(small.window_dcpa_m, large.window_dcpa_m)
        self.assertGreater(large.required_separation_m, small.required_separation_m)

    def test_equal_velocity_and_current_overlap(self):
        r, = screen(target("parallel", 0, 5, 5, 0, envelope=hull()))
        self.assertEqual(r.window_tcpa_s, 0)
        self.assertEqual(r.status, ScreenStatus.POTENTIAL_CONFLICT)

    def test_rotation_invariance(self):
        a, = screen(target("a", 50, -50, 0, 5, envelope=hull()))
        b, = screen(target("a", 50, 50, -5, 0, envelope=hull()), velocity=(0, 5))
        self.assertAlmostEqual(a.window_dcpa_m, b.window_dcpa_m)
        self.assertAlmostEqual(a.raw_tcpa_s, b.raw_tcpa_s)
        self.assertEqual(a.status, b.status)

    def test_duplicate_id_and_invalid_settings(self):
        t = target("a", 50, 0, 0, 0, envelope=hull())
        with self.assertRaises(ValueError):
            screen(t, t)
        with self.assertRaises(ValueError):
            screen(t, horizon=0)

    def test_geometry_loading_and_envelope_are_separate(self):
        values = dict(
            vessel_id="example", loading_id="freshwater", source_reference="synthetic",
            basis="synthetic_test", length_between_perpendiculars_m=48.41,
            length_overall_m=51.5, maximum_beam_m=9, hydrostatic_beam_m=9, draft_m=3.075,
            displacement_mass_kg=1_000_000, water_density_kg_m3=1000,
        )
        g = VesselGeometry(**values)
        self.assertAlmostEqual(g.displacement_volume_m3, 1000)
        self.assertAlmostEqual(g.implied_block_coefficient, 0.74642, places=3)
        self.assertGreater(g.hull_envelope(reference_offset_bound_m=2).bounding_radius_m, 27)
        with self.assertRaises(ValidationError):
            VesselGeometry(**{**values, "draft_m": 1})
        with self.assertRaises(ValidationError):
            VesselGeometry(**{**values, "length_overall_m": 40})
        with self.assertRaises(ValidationError):
            VesselGeometry(**{**values, "water_density_kg_m3": math.nan})


if __name__ == "__main__":
    unittest.main()
