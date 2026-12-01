"""Kinematic ETA estimates for piecewise-linear speed profiles."""

from __future__ import annotations

from math import isfinite
from typing import Sequence

from .segmenter import RouteSegment


def estimate_segment_eta(
    distance_m: float,
    start_speed_mps: float,
    end_speed_mps: float,
) -> float:
    """Estimate segment travel time from the mean boundary speed.

    This is exact for constant acceleration over a segment. It is a planning
    approximation when the profile contains additional within-segment speed changes.
    """
    distance = float(distance_m)
    start_speed = float(start_speed_mps)
    end_speed = float(end_speed_mps)
    if not all(isfinite(value) for value in (distance, start_speed, end_speed)):
        raise ValueError("ETA inputs must be finite")
    if distance < 0 or start_speed < 0 or end_speed < 0:
        raise ValueError("distance and speeds must be non-negative")
    mean_speed = 0.5 * (start_speed + end_speed)
    if distance > 0 and mean_speed <= 0:
        raise ValueError("positive distance requires positive mean speed")
    return 0.0 if distance == 0 else distance / mean_speed


def estimate_route_eta(
    segments: Sequence[RouteSegment],
    node_speeds_mps: Sequence[float],
) -> tuple[float, tuple[float, ...]]:
    """Return total ETA and per-segment ETA values."""
    if len(node_speeds_mps) != len(segments) + 1:
        raise ValueError("node_speeds_mps must have one more entry than segments")
    segment_times = tuple(
        estimate_segment_eta(segment.length_m, node_speeds_mps[index], node_speeds_mps[index + 1])
        for index, segment in enumerate(segments)
    )
    return sum(segment_times), segment_times
