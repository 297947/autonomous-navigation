"""Polyline tracking helpers for deterministic ship route-following baselines."""

from __future__ import annotations

from bisect import bisect_right
from math import hypot, isfinite, pi
from typing import Sequence

Point2D = tuple[float, float]


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    angle = float(angle_rad)
    if not isfinite(angle):
        raise ValueError("angle_rad must be finite")
    return (angle + pi) % (2.0 * pi) - pi


def cumulative_route_lengths(route: Sequence[Point2D]) -> list[float]:
    """Return cumulative segment lengths, starting at zero."""
    if len(route) < 2:
        raise ValueError("route must contain at least two points")
    points = [(float(point[0]), float(point[1])) for point in route]
    if any(not isfinite(value) for point in points for value in point):
        raise ValueError("route coordinates must be finite")
    cumulative = [0.0]
    for first, second in zip(points, points[1:]):
        segment_length = hypot(second[0] - first[0], second[1] - first[1])
        if segment_length <= 1e-9:
            raise ValueError("route must not contain consecutive duplicate points")
        cumulative.append(cumulative[-1] + segment_length)
    return cumulative


def project_onto_polyline(
    route: Sequence[Point2D],
    cumulative_lengths: Sequence[float],
    position: Point2D,
    *,
    min_segment_index: int = 0,
) -> tuple[int, float, Point2D, float]:
    """Project a point onto the remaining route without moving progress backwards."""
    if len(route) < 2 or len(cumulative_lengths) != len(route):
        raise ValueError("route and cumulative_lengths must describe one polyline")
    x, y = map(float, position)
    if not isfinite(x) or not isfinite(y):
        raise ValueError("position must be finite")
    if not 0 <= min_segment_index < len(route) - 1:
        raise ValueError("min_segment_index is outside the route")

    best: tuple[float, int, float, Point2D] | None = None
    for index in range(min_segment_index, len(route) - 1):
        x0, y0 = map(float, route[index])
        x1, y1 = map(float, route[index + 1])
        dx, dy = x1 - x0, y1 - y0
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-18:
            continue
        fraction = ((x - x0) * dx + (y - y0) * dy) / length_sq
        fraction = min(1.0, max(0.0, fraction))
        closest = (x0 + fraction * dx, y0 + fraction * dy)
        distance_sq = (x - closest[0]) ** 2 + (y - closest[1]) ** 2
        candidate = (distance_sq, index, fraction, closest)
        if best is None or candidate[0] < best[0]:
            best = candidate

    if best is None:
        raise ValueError("route has no non-degenerate segments")
    distance_sq, index, fraction, closest = best
    segment_length = float(cumulative_lengths[index + 1] - cumulative_lengths[index])
    progress = float(cumulative_lengths[index]) + fraction * segment_length
    return index, progress, closest, hypot(distance_sq, 0.0)


def point_at_route_distance(
    route: Sequence[Point2D],
    cumulative_lengths: Sequence[float],
    distance_m: float,
) -> Point2D:
    """Interpolate a point at an along-track distance, clamped to route endpoints."""
    distance = float(distance_m)
    if not isfinite(distance):
        raise ValueError("distance_m must be finite")
    if len(route) < 2 or len(cumulative_lengths) != len(route):
        raise ValueError("route and cumulative_lengths must describe one polyline")
    if distance <= 0.0:
        return float(route[0][0]), float(route[0][1])
    if distance >= cumulative_lengths[-1]:
        return float(route[-1][0]), float(route[-1][1])

    index = max(0, bisect_right(cumulative_lengths, distance) - 1)
    segment_length = float(cumulative_lengths[index + 1] - cumulative_lengths[index])
    fraction = (distance - float(cumulative_lengths[index])) / segment_length
    x0, y0 = map(float, route[index])
    x1, y1 = map(float, route[index + 1])
    return x0 + fraction * (x1 - x0), y0 + fraction * (y1 - y0)


def lookahead_target(
    route: Sequence[Point2D],
    cumulative_lengths: Sequence[float],
    position: Point2D,
    lookahead_m: float,
    *,
    min_segment_index: int = 0,
) -> tuple[Point2D, int, float, float]:
    """Return LOS target, segment index, along-track progress and cross-track error."""
    lookahead = float(lookahead_m)
    if not isfinite(lookahead) or lookahead <= 0:
        raise ValueError("lookahead_m must be finite and positive")
    index, progress, _closest, cross_track = project_onto_polyline(
        route,
        cumulative_lengths,
        position,
        min_segment_index=min_segment_index,
    )
    target = point_at_route_distance(
        route, cumulative_lengths, progress + lookahead
    )
    return target, index, progress, cross_track


def rate_limit(
    current_value: float,
    target_value: float,
    maximum_rate_per_s: float,
    time_step_s: float,
) -> float:
    """Limit a scalar actuator command's change per second."""
    current, target, rate, dt = map(
        float, (current_value, target_value, maximum_rate_per_s, time_step_s)
    )
    if not all(isfinite(value) for value in (current, target, rate, dt)):
        raise ValueError("rate limiter inputs must be finite")
    if rate < 0 or dt < 0:
        raise ValueError("maximum rate and time step must be non-negative")
    maximum_change = rate * dt
    return min(current + maximum_change, max(current - maximum_change, target))
