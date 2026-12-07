"""Metric route segmentation and discrete curvature proxies."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, hypot, isfinite, pi
from typing import Sequence

Point2D = tuple[float, float]


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    angle = float(angle_rad)
    if not isfinite(angle):
        raise ValueError("angle_rad must be finite")
    return (angle + pi) % (2.0 * pi) - pi


@dataclass(frozen=True, slots=True)
class RouteSegment:
    """One straight route leg with turn geometry at its endpoints."""

    index: int
    start_east_m: float
    start_north_m: float
    end_east_m: float
    end_north_m: float
    length_m: float
    course_rad: float
    turn_angle_start_rad: float
    turn_angle_end_rad: float
    curvature_start_per_m: float
    curvature_end_per_m: float
    curvature_proxy_per_m: float


def build_route_segments(
    route: Sequence[Point2D],
    *,
    minimum_turn_length_m: float = 25.0,
    curvature_profile_per_m: Sequence[float] | None = None,
) -> tuple[RouteSegment, ...]:
    """Convert an ENU polyline into metric legs with explicit or proxy curvature.

    When curvature_profile_per_m is supplied, its value at each route vertex is
    used directly (absolute magnitude) for speed constraints. Otherwise, corner
    curvature is estimated as |course change| divided by half the adjacent-leg
    length, floored by minimum_turn_length_m. The fallback is a planning proxy,
    not a continuous-curvature reconstruction or an MMG-derived turning radius.
    """
    minimum_turn_length = float(minimum_turn_length_m)
    if not isfinite(minimum_turn_length) or minimum_turn_length <= 0.0:
        raise ValueError("minimum_turn_length_m must be finite and positive")
    if len(route) < 2:
        raise ValueError("route must contain at least two points")

    points = [(float(point[0]), float(point[1])) for point in route]
    if any(not isfinite(value) for point in points for value in point):
        raise ValueError("route coordinates must be finite")

    lengths: list[float] = []
    courses: list[float] = []
    for start, end in zip(points, points[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = hypot(dx, dy)
        if length <= 1e-9:
            raise ValueError("route must not contain consecutive duplicate points")
        lengths.append(length)
        courses.append(atan2(dy, dx))

    turn_angles = [0.0] * len(points)
    discrete_turn_curvatures = [0.0] * len(points)
    for node_index in range(1, len(points) - 1):
        turn = wrap_angle_rad(courses[node_index] - courses[node_index - 1])
        turn_length = max(
            minimum_turn_length,
            0.5 * (lengths[node_index - 1] + lengths[node_index]),
        )
        turn_angles[node_index] = turn
        discrete_turn_curvatures[node_index] = abs(turn) / turn_length

    if curvature_profile_per_m is None:
        turn_curvatures = discrete_turn_curvatures
    else:
        if len(curvature_profile_per_m) != len(points):
            raise ValueError(
                "curvature_profile_per_m must contain one value per route point"
            )
        supplied_curvature = [float(value) for value in curvature_profile_per_m]
        if not all(isfinite(value) for value in supplied_curvature):
            raise ValueError("curvature_profile_per_m values must be finite")
        turn_curvatures = [abs(value) for value in supplied_curvature]

    segments = []
    for index, (start, end) in enumerate(zip(points, points[1:])):
        curvature_start = turn_curvatures[index]
        curvature_end = turn_curvatures[index + 1]
        segments.append(
            RouteSegment(
                index=index,
                start_east_m=start[0],
                start_north_m=start[1],
                end_east_m=end[0],
                end_north_m=end[1],
                length_m=lengths[index],
                course_rad=courses[index],
                turn_angle_start_rad=turn_angles[index],
                turn_angle_end_rad=turn_angles[index + 1],
                curvature_start_per_m=curvature_start,
                curvature_end_per_m=curvature_end,
                curvature_proxy_per_m=max(curvature_start, curvature_end),
            )
        )
    return tuple(segments)
