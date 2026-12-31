import unittest
from dataclasses import replace
from math import cos, sin
from types import SimpleNamespace

from scripts.run_p512_motion import benchmark
from shipnav.local_planner.motion_ensemble import MotionBank, aggregate_screen, screen_modes
from shipnav.local_planner.target_tracking import IngestStatus, Observation, TrackingConfig
from shipnav.local_planner.traffic_screen import ScreenStatus


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.cfg = TrackingConfig(5, 100, 10, 0.1, 0.3, 0)
        self.bank = MotionBank(self.cfg, sigma_m=1, discount=0.8)

    def report(self, t, key="A"):
        angle = 0.05*t
        return Observation(key, t, (80*sin(angle), 80*(1-cos(angle))),
                           (4*cos(angle), 4*sin(angle)))

    def forecast(self, t, key="A"):
        return self.bank.predict(key, now_s=t, offsets_s=(0, 10, 20))

    def test_causal_update_and_isolation(self):
        for t, weight in [(0, 0), (10, 0.5), (20, None)]:
            self.bank.ingest(self.report(t), received_at_s=t)
            f = self.forecast(t)
            if weight is not None:
                self.assertEqual(f.turn_weight, weight)
        self.assertGreater(f.turn_weight, 0.99)
        self.assertEqual(self.bank.ingest(self.report(20), received_at_s=20),
                         IngestStatus.OUT_OF_ORDER)
        self.bank.ingest(self.report(20, "B"), received_at_s=20)
        self.assertEqual(self.forecast(20, "B").turn_weight, 0)
        self.assertEqual(self.forecast(20), f)
        self.assertFalse(self.forecast(26).positions_m)
        self.bank.ingest(self.report(32), received_at_s=32)
        self.assertEqual(self.forecast(32).turn_weight, 0)

    def test_tangent_and_limits(self):
        for t in (0, 10):
            self.bank.ingest(self.report(t), received_at_s=t)
        f = self.forecast(10)
        self.assertEqual(f.finite_turn_positions(10)[:2], f.positions_m[:2])
        self.assertNotEqual(f.finite_turn_positions(10)[2], f.positions_m[2])
        self.assertEqual(f.finite_turn_positions(0), tuple(p.position_m for p in f.cv.points))
        with self.assertRaises(ValueError):
            f.finite_turn_positions(3)
        with self.assertRaises(ValueError):
            MotionBank(self.cfg, sigma_m=0, discount=1)

    def test_innovation_quarantine(self):
        self.bank = MotionBank(replace(self.cfg, max_position_innovation_m=1),
                               sigma_m=1, discount=1)
        self.bank.ingest(self.report(0), received_at_s=0)
        self.assertEqual(self.bank.ingest(self.report(10), received_at_s=10),
                         IngestStatus.INNOVATION_REJECTED)
        self.assertEqual(self.forecast(10).positions_m, ())

    def test_multi_target_veto(self):
        clear = dict.fromkeys(("cv", "ctrv"), ScreenStatus.NO_NOMINAL_CONFLICT)
        conflict = clear | {"cv": ScreenStatus.POTENTIAL_CONFLICT}
        self.assertEqual(aggregate_screen({"A": clear, "C": conflict}),
                         ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(aggregate_screen({"A": clear, "C": {}}), ScreenStatus.UNKNOWN)
        self.assertEqual(aggregate_screen({}), ScreenStatus.UNKNOWN)

    def test_missing_peers(self):
        result = screen_modes(SimpleNamespace(vessel_id="B"), {}, expected_ids={"A", "C"},
                              domain=None, condition_id="", now_s=0, config=None, bounds={})
        self.assertEqual(set(result), {"A", "C"})
        for statuses in result.values():
            self.assertEqual(set(statuses.values()), {ScreenStatus.UNKNOWN})

    def test_overtaking_disagreement_is_retained(self):
        result = benchmark("overtaking")
        rows = result["proposal"]["epochs"]
        self.assertFalse(rows[0]["both_clear"])
        self.assertEqual(rows[2]["screens"]["cv"], ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(rows[2]["screens"]["ctrv"], ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertFalse(rows[2]["both_clear"])
        self.assertTrue(all(not e["both_clear"] for e in result["hold"]["epochs"]))
