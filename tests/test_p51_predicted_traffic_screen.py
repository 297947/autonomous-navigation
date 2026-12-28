import math
import unittest

from shipnav.local_planner.predicted_traffic_screen import screen_predicted_paths
from shipnav.local_planner.target_tracking import (
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
)
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.schemas.vessel import HullEnvelope

HULL = HullEnvelope(length_overall_m=10, maximum_beam_m=3, reference_offset_bound_m=0)
CFG = TrackingConfig(15, 90, 12, 0.1, 0.1, 0.05)


def observation(t, x, y, vx, vy):
    return Observation("target", t, (x, y), (vx, vy), HULL)


def circle(t):
    w = 0.03
    u = 5
    return observation(t, u*math.sin(w*t)/w, u*(1-math.cos(w*t))/w,
                       u*math.cos(w*t), u*math.sin(w*t))


def screen(prediction, now=10, horizon=40, own=(0, 0), max_segment=10):
    result, = screen_predicted_paths(
        own_position_m=own, own_ground_velocity_mps=(0, 0), own_envelope=HULL,
        predictions=(prediction,), now_s=now, horizon_s=horizon,
        max_segment_s=max_segment, additional_clearance_m=0,
    )
    return result


class PredictedScreenTests(unittest.TestCase):
    def test_cv_and_turn_prediction_produce_distinct_nominal_assessments(self):
        tracker = TargetTracker(CFG)
        for t in (0, 10):
            tracker.ingest(circle(t), received_at_s=t)
        cv = tracker.predict("target", now_s=10, offsets_s=(0, 10, 20, 30, 40),
                             model=MotionModel.CV)
        turn = tracker.predict("target", now_s=10, offsets_s=(0, 10, 20, 30, 40),
                               model=MotionModel.CTRV)
        position = circle(50).position_m
        a = screen(cv, own=position)
        b = screen(turn, own=position)
        self.assertEqual(a.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(b.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertAlmostEqual(b.nominal_distance_m, 0, places=9)

    def test_checks_between_samples_and_rejects_excessive_gap(self):
        tracker = TargetTracker(CFG)
        tracker.ingest(observation(0, -100, 0, 10, 0), received_at_s=0)
        p = tracker.predict("target", now_s=0, offsets_s=(0, 20), model=MotionModel.CV)
        r = screen(p, now=0, horizon=20, max_segment=20)
        self.assertEqual(r.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(r.closest_offset_s, 10)
        self.assertEqual(r.nominal_distance_m, 0)
        self.assertEqual(screen(p, now=0, horizon=20).status, ScreenStatus.UNKNOWN)

    def test_missing_and_stale_data_not_cleared(self):
        tracker = TargetTracker(CFG)
        tracker.ingest(observation(0, 0, 0, 1, 0), received_at_s=0)
        p = tracker.predict("target", now_s=20, offsets_s=(0, 10), model=MotionModel.CV)
        self.assertEqual(screen(p, now=20, horizon=10).status, ScreenStatus.UNKNOWN)

    def test_missing_start_or_end_is_unknown(self):
        tracker = TargetTracker(CFG)
        tracker.ingest(observation(0, 100, 0, 1, 0), received_at_s=0)
        for times in ((1, 10), (0, 5)):
            p = tracker.predict("target", now_s=0, offsets_s=times, model=MotionModel.CV)
            self.assertEqual(screen(p, now=0, horizon=10).status, ScreenStatus.UNKNOWN)


if __name__ == "__main__":
    unittest.main()
