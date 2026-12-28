import math
import unittest
from dataclasses import replace

import numpy as np

from shipnav.local_planner.target_tracking import (
    IngestStatus,
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
)

COV = tuple(tuple(float(v) for v in row) for row in np.diag([4, 4, 0.2, 0.2]))
CFG = TrackingConfig(
    max_age_s=15, max_extrapolation_s=90, max_turn_observation_gap_s=12,
    min_course_speed_mps=0.1, max_abs_turn_rate_radps=0.1,
    acceleration_std_mps2=0.05, history_size=4, max_tracks=3,
)


def obs(t, x=0, y=0, vx=2, vy=0, ident="a", covariance=None):
    return Observation(ident, t, (x, y), (vx, vy), covariance_enu=covariance)


def circle(t, omega=0.03, speed=5.0, covariance=None):
    return obs(t, speed * math.sin(omega*t)/omega,
               speed*(1-math.cos(omega*t))/omega,
               speed*math.cos(omega*t), speed*math.sin(omega*t), covariance=covariance)


class TrackingTests(unittest.TestCase):
    def add(self, tracker, observation):
        self.assertEqual(tracker.ingest(observation, received_at_s=observation.observed_at_s),
                         IngestStatus.ACCEPTED)

    def test_cv_time_alignment(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, obs(10, x=10, vx=2, vy=1))
        p = tracker.predict("a", now_s=13, offsets_s=(0, 10), model=MotionModel.CV)
        self.assertEqual(p.status, "predicted")
        self.assertEqual(p.points[0].position_m, (16, 3))
        self.assertEqual(p.points[1].position_m, (36, 13))
        self.assertEqual(p.points[1].time_s, 23)
        self.assertIsNone(p.points[0].covariance_enu)

    def test_ctrv_improves_ideal_turning_trajectory(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, circle(0))
        self.add(tracker, circle(10))
        cv = tracker.predict("a", now_s=10, offsets_s=(40,), model=MotionModel.CV)
        ctrv = tracker.predict("a", now_s=10, offsets_s=(40,), model=MotionModel.CTRV)
        truth = circle(50).position_m
        self.assertAlmostEqual(ctrv.course_turn_rate_radps, 0.03)
        self.assertGreater(math.dist(cv.points[0].position_m, truth), 100)
        self.assertLess(math.dist(ctrv.points[0].position_m, truth), 1e-10)

    def test_straight_and_near_zero_turn(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, obs(0, vx=5))
        self.add(tracker, obs(10, x=50, vx=5))
        ctrv = tracker.predict("a", now_s=10, offsets_s=(40,), model=MotionModel.CTRV)
        self.assertEqual(ctrv.used_model, MotionModel.CTRV)
        self.assertAlmostEqual(ctrv.points[0].position_m[0], 250)
        self.assertAlmostEqual(ctrv.points[0].position_m[1], 0)

    def test_course_wrap_and_low_speed_fallback(self):
        tracker = TargetTracker(CFG)
        def direction(t, angle, ident):
            return obs(t, vx=2*math.cos(angle), vy=2*math.sin(angle), ident=ident)
        self.add(tracker, direction(0, math.radians(179), "a"))
        self.add(tracker, direction(5, math.radians(-179), "a"))
        p = tracker.predict("a", now_s=5, offsets_s=(5,), model=MotionModel.CTRV)
        self.assertAlmostEqual(p.course_turn_rate_radps, math.radians(2)/5)
        self.add(tracker, obs(0, vx=0, vy=0, ident="b"))
        self.add(tracker, obs(5, vx=0, vy=0, ident="b"))
        p = tracker.predict("b", now_s=5, offsets_s=(5,), model=MotionModel.CTRV)
        self.assertEqual(p.used_model, MotionModel.CV)
        self.assertEqual(p.reason, "course_undefined_at_low_speed")

    def test_insufficient_gap_and_turn_limit_fallback(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, obs(0))
        p = tracker.predict("a", now_s=0, offsets_s=(5,), model=MotionModel.CTRV)
        self.assertEqual(p.reason, "insufficient_history")
        self.add(tracker, obs(13, vx=0, vy=2))
        p = tracker.predict("a", now_s=13, offsets_s=(1,), model=MotionModel.CTRV)
        self.assertEqual(p.reason, "turn_observation_gap")
        self.add(tracker, obs(14, vx=2, vy=0))
        p = tracker.predict("a", now_s=14, offsets_s=(1,), model=MotionModel.CTRV)
        self.assertEqual(p.reason, "course_change_outside_configured_limit")

    def test_stale_future_duplicate_and_capacity(self):
        cfg = replace(CFG, max_tracks=1)
        tracker = TargetTracker(cfg)
        self.add(tracker, obs(10))
        self.assertEqual(tracker.ingest(obs(9), received_at_s=10), IngestStatus.OUT_OF_ORDER)
        self.assertEqual(tracker.ingest(obs(10), received_at_s=10), IngestStatus.OUT_OF_ORDER)
        self.assertEqual(tracker.ingest(obs(20), received_at_s=18), IngestStatus.FUTURE)
        self.assertEqual(tracker.ingest(obs(0), received_at_s=20), IngestStatus.STALE)
        self.assertEqual(tracker.ingest(obs(10, ident="b"), received_at_s=10),
                         IngestStatus.CAPACITY)
        p = tracker.predict("a", now_s=26, offsets_s=(0,), model=MotionModel.CV)
        self.assertEqual(p.status, "unknown")
        self.assertEqual(p.points, ())
        self.assertTrue(tracker.remove("a"))
        self.assertFalse(tracker.remove("a"))

    def test_position_jump_quarantines_not_clears_track(self):
        tracker = TargetTracker(replace(CFG, max_position_innovation_m=30))
        self.add(tracker, obs(0))
        self.assertEqual(tracker.ingest(obs(5, x=1000), received_at_s=5),
                         IngestStatus.INNOVATION_REJECTED)
        p = tracker.predict("a", now_s=5, offsets_s=(0,), model=MotionModel.CV)
        self.assertEqual(p.status, "unknown")
        self.assertEqual(p.reason, "position_innovation_quarantine")
        self.add(tracker, obs(6, x=12))
        p = tracker.predict("a", now_s=6, offsets_s=(0,), model=MotionModel.CV)
        self.assertEqual(p.status, "predicted")

    def test_horizon_and_multiple_targets(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, obs(0, ident="a"))
        self.add(tracker, obs(0, ident="b"))
        predictions = tracker.predict_all(now_s=0, offsets_s=(0, 1), model=MotionModel.CV)
        self.assertEqual([p.target_id for p in predictions], ["a", "b"])
        p = tracker.predict("a", now_s=1, offsets_s=(90,), model=MotionModel.CV)
        self.assertEqual(p.reason, "extrapolation_limit")
        with self.assertRaises(ValueError):
            tracker.predict("a", now_s=0, offsets_s=(2, 1), model=MotionModel.CV)

    def test_covariance_propagation_and_validation(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, circle(0, covariance=COV))
        self.add(tracker, circle(10, covariance=COV))
        p = tracker.predict("a", now_s=10, offsets_s=(0, 20), model=MotionModel.CTRV)
        c0 = np.asarray(p.points[0].covariance_enu)
        c1 = np.asarray(p.points[1].covariance_enu)
        self.assertGreater(np.trace(c1[:2, :2]), np.trace(c0[:2, :2]))
        self.assertGreaterEqual(np.linalg.eigvalsh(c1).min(), -1e-9)
        self.assertIn("conditional", p.covariance_scope)
        with self.assertRaises(ValueError):
            obs(0, covariance=((-1, 0, 0, 0), (0, 1, 0, 0),
                               (0, 0, 1, 0), (0, 0, 0, 1)))
        with self.assertRaises(ValueError):
            obs(0, x=float("nan"))

    def test_cv_kalman_reduces_noisy_constant_velocity_example(self):
        tracker = TargetTracker(CFG)
        for t, noise in enumerate((2.0, -2.0, 2.0, -2.0)):
            self.add(tracker, obs(t, x=5*t+noise, vx=5+noise/2, covariance=COV))
        no_filter = tracker.predict("a", now_s=3, offsets_s=(5,), model=MotionModel.CV)
        filtered = tracker.predict("a", now_s=3, offsets_s=(5,), model=MotionModel.CV_KALMAN)
        self.assertEqual(filtered.used_model, MotionModel.CV_KALMAN)
        self.assertLess(abs(filtered.points[0].position_m[0]-40),
                        abs(no_filter.points[0].position_m[0]-40))
        self.assertIsNotNone(filtered.points[0].covariance_enu)

    def test_kalman_missing_covariance_fallback(self):
        tracker = TargetTracker(CFG)
        self.add(tracker, obs(0))
        self.add(tracker, obs(1, x=2))
        p = tracker.predict("a", now_s=1, offsets_s=(5,), model=MotionModel.CV_KALMAN)
        self.assertEqual(p.used_model, MotionModel.CV)
        self.assertEqual(p.reason, "kalman_covariance_or_history_unavailable")
        self.assertIsNone(p.points[0].covariance_enu)


if __name__ == "__main__":
    unittest.main()
