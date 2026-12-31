"""Nominal P5.1 screening of predicted target tracks in offline ENU simulations.

Piecewise-linear chords are checked against circular envelopes and an own-ship
constant-ground-velocity baseline. This is not a continuous-turn swept-hull
validator, collision probability, COLREGs decision or operational safety gate.
"""

from dataclasses import dataclass
from math import hypot, isclose, isfinite
from typing import Sequence

from shipnav.local_planner.target_tracking import TrackPrediction
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.schemas.vessel import HullEnvelope


@dataclass(frozen=True)
class PredictedPathScreen:
    target_id: str
    status: ScreenStatus
    reason: str
    closest_offset_s: float | None = None
    nominal_distance_m: float | None = None
    required_separation_m: float | None = None
    nominal_clearance_m: float | None = None


def _pair(v: Sequence[float]) -> tuple[float, float]:
    if len(v) != 2 or not all(isfinite(x) for x in v):
        raise ValueError("position and velocity require two finite ENU components")
    return float(v[0]), float(v[1])


def screen_predicted_paths(
    *,
    own_position_m: tuple[float, float],
    own_ground_velocity_mps: tuple[float, float],
    own_envelope: HullEnvelope,
    predictions: Sequence[TrackPrediction],
    now_s: float,
    horizon_s: float,
    max_segment_s: float,
    additional_clearance_m: float,
) -> tuple[PredictedPathScreen, ...]:
    """Check nominal closest approach along each prediction chord including endpoints.

    The actual continuous motion between target samples (and own-ship manoeuvres)
    is not certified. Covariance is not incorporated into the geometric margin.
    Invalid/incomplete coverage and unavailable envelopes/tracks remain unknown.
    """
    ox, oy = _pair(own_position_m)
    vx, vy = _pair(own_ground_velocity_mps)
    if not all(isfinite(v) for v in (
        now_s, horizon_s, max_segment_s, additional_clearance_m
    )) or horizon_s <= 0 or max_segment_s <= 0 or additional_clearance_m < 0:
        raise ValueError("finite positive horizon/segment and nonnegative clearance required")
    ids = [p.target_id for p in predictions]
    if len(ids) != len(set(ids)) or any(not tid for tid in ids):
        raise ValueError("unique nonempty target IDs required")
    results = []
    for p in predictions:
        if p.status != "predicted" or p.envelope is None:
            results.append(PredictedPathScreen(
                p.target_id, ScreenStatus.UNKNOWN, "unavailable_track_or_envelope"
            ))
            continue
        times = tuple(point.time_s - now_s for point in p.points)
        valid = (
            len(times) >= 2 and all(isfinite(t) for t in times)
            and isclose(times[0], 0, abs_tol=1e-6)
            and isclose(times[-1], horizon_s, rel_tol=0, abs_tol=1e-6)
            and all(0 < b-a <= max_segment_s + 1e-6 for a, b in zip(times, times[1:]))
            and all(len(point.position_m) == 2 and all(isfinite(v) for v in point.position_m)
                    for point in p.points)
        )
        if not valid:
            results.append(PredictedPathScreen(
                p.target_id, ScreenStatus.UNKNOWN, "incomplete_or_invalid_prediction_coverage"
            ))
            continue
        relative = [
            (point.position_m[0] - ox - vx * t, point.position_m[1] - oy - vy * t)
            for point, t in zip(p.points, times)
        ]
        best = (float("inf"), 0.0)
        for (x, y), (x1, y1), t0, t1 in zip(relative, relative[1:], times, times[1:]):
            dx, dy = x1-x, y1-y
            norm_sq = dx*dx + dy*dy
            alpha = 0.0 if norm_sq == 0.0 else max(0.0, min(1.0, -(x*dx+y*dy)/norm_sq))
            distance = hypot(x + alpha*dx, y + alpha*dy)
            best = min(best, (distance, t0 + alpha*(t1-t0)))
        required = (
            own_envelope.bounding_radius_m + p.envelope.bounding_radius_m
            + additional_clearance_m
        )
        if not all(isfinite(v) for v in (*best, required)):
            results.append(PredictedPathScreen(
                p.target_id, ScreenStatus.UNKNOWN, "nonfinite_nominal_separation"
            ))
            continue
        clearance = best[0] - required
        results.append(PredictedPathScreen(
            p.target_id,
            ScreenStatus.POTENTIAL_CONFLICT if clearance <= 0 else ScreenStatus.NO_NOMINAL_CONFLICT,
            "nominal_chord_overlap" if clearance <= 0 else "nominal_chord_separation",
            closest_offset_s=best[1], nominal_distance_m=best[0],
            required_separation_m=required, nominal_clearance_m=clearance,
        ))
    return tuple(results)
