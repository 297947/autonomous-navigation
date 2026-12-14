"""Continuous-curvature route smoothing with symmetric clothoid corner transitions.

The generated centreline is G2-continuous: position, tangent and curvature are
continuous at each straight/clothoid/arc junction. Curvature rate is bounded
and piecewise constant within the clothoid ramps; it is not claimed to be
continuous at the ramp boundaries.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, ceil, cos, hypot, isfinite, pi, sin
from typing import Any, Sequence

from shapely.geometry import LineString

Point2D = tuple[float, float]


@dataclass(frozen=True)
class SmoothedRoute:
    """A sampled G2 route and its analytic curvature profile."""

    coordinates: tuple[Point2D, ...]
    headings_rad: tuple[float, ...]
    curvature_inv_m: tuple[float, ...]
    curvature_rate_inv_m2: tuple[float, ...]
    arc_lengths_m: tuple[float, ...]
    turn_angles_rad: tuple[float, ...]
    setbacks_m: tuple[float, ...]
    design_length_m: float
    max_abs_curvature_inv_m: float
    max_abs_curvature_rate_inv_m2: float
    max_chord_error_m: float


def _collapse_collinear_points(
    points: Sequence[Point2D], *, tolerance_m: float
) -> list[Point2D]:
    """Remove only forward-collinear intermediate vertices without changing the path."""
    simplified: list[Point2D] = []
    for point in points:
        simplified.append(point)
        while len(simplified) >= 3:
            first, middle, last = simplified[-3:]
            first_to_middle = (
                middle[0] - first[0],
                middle[1] - first[1],
            )
            middle_to_last = (
                last[0] - middle[0],
                last[1] - middle[1],
            )
            first_to_last = (
                last[0] - first[0],
                last[1] - first[1],
            )
            chord_length = hypot(*first_to_last)
            if chord_length <= 1e-9:
                break
            cross = (
                first_to_middle[0] * middle_to_last[1]
                - first_to_middle[1] * middle_to_last[0]
            )
            forward = (
                first_to_middle[0] * middle_to_last[0]
                + first_to_middle[1] * middle_to_last[1]
            ) > 0.0
            if forward and abs(cross) / chord_length <= tolerance_m:
                simplified.pop(-2)
            else:
                break
    return simplified


def _clothoid_profile(
    arc_length_m: float,
    *,
    turn_sign: float,
    max_curvature_inv_m: float,
    transition_length_m: float,
    circular_length_m: float,
) -> tuple[float, float, float]:
    """Return heading change, signed curvature and signed curvature rate."""
    transition = transition_length_m
    circular_end = transition + circular_length_m
    total_length = 2.0 * transition + circular_length_m
    s = min(total_length, max(0.0, float(arc_length_m)))

    if s <= transition:
        heading = 0.5 * max_curvature_inv_m * s * s / transition
        curvature = max_curvature_inv_m * s / transition
        curvature_rate = (
            max_curvature_inv_m / transition
            if 0.0 < s < transition
            else 0.0
        )
    elif s <= circular_end:
        heading = (
            0.5 * max_curvature_inv_m * transition
            + max_curvature_inv_m * (s - transition)
        )
        curvature = max_curvature_inv_m
        curvature_rate = 0.0
    else:
        exit_distance = s - circular_end
        heading = (
            0.5 * max_curvature_inv_m * transition
            + max_curvature_inv_m * circular_length_m
            + max_curvature_inv_m * exit_distance
            - 0.5
            * max_curvature_inv_m
            * exit_distance
            * exit_distance
            / transition
        )
        curvature = max_curvature_inv_m * (
            1.0 - exit_distance / transition
        )
        curvature_rate = (
            -max_curvature_inv_m / transition
            if 0.0 < exit_distance < transition
            else 0.0
        )

    return (
        turn_sign * heading,
        turn_sign * curvature,
        turn_sign * curvature_rate,
    )


def _integrate_symmetric_clothoid(
    turn_angle_rad: float,
    *,
    max_curvature_inv_m: float,
    transition_length_m: float,
    sample_spacing_m: float,
) -> tuple[
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    float,
    float,
]:
    """Integrate a symmetric clothoid-arc-clothoid using Simpson quadrature."""
    turn_sign = 1.0 if turn_angle_rad > 0.0 else -1.0
    turn_abs = abs(turn_angle_rad)
    circular_length = (
        turn_abs / max_curvature_inv_m - transition_length_m
    )
    if circular_length < -1e-9:
        raise ValueError(
            "transition_length_m is too long for the requested turn "
            "and maximum curvature"
        )
    circular_length = max(0.0, circular_length)
    total_length = 2.0 * transition_length_m + circular_length
    sample_count = max(2, ceil(total_length / sample_spacing_m))
    sample_step = total_length / sample_count
    arc_lengths = [index * sample_step for index in range(sample_count + 1)]

    headings: list[float] = []
    curvatures: list[float] = []
    curvature_rates: list[float] = []
    for arc_length in arc_lengths:
        heading, curvature, curvature_rate = _clothoid_profile(
            arc_length,
            turn_sign=turn_sign,
            max_curvature_inv_m=max_curvature_inv_m,
            transition_length_m=transition_length_m,
            circular_length_m=circular_length,
        )
        headings.append(heading)
        curvatures.append(curvature)
        curvature_rates.append(curvature_rate)

    east = [0.0]
    north = [0.0]
    for index in range(sample_count):
        start_s = arc_lengths[index]
        end_s = arc_lengths[index + 1]
        midpoint_s = 0.5 * (start_s + end_s)
        step = end_s - start_s
        start_heading = headings[index]
        end_heading = headings[index + 1]
        midpoint_heading = _clothoid_profile(
            midpoint_s,
            turn_sign=turn_sign,
            max_curvature_inv_m=max_curvature_inv_m,
            transition_length_m=transition_length_m,
            circular_length_m=circular_length,
        )[0]
        delta_east = step / 6.0 * (
            cos(start_heading)
            + 4.0 * cos(midpoint_heading)
            + cos(end_heading)
        )
        delta_north = step / 6.0 * (
            sin(start_heading)
            + 4.0 * sin(midpoint_heading)
            + sin(end_heading)
        )
        east.append(east[-1] + delta_east)
        north.append(north[-1] + delta_north)

    return (
        east,
        north,
        headings,
        curvatures,
        curvature_rates,
        arc_lengths,
        total_length,
        circular_length,
    )


def smooth_route_with_clothoids(
    coordinates: Sequence[Sequence[float]],
    *,
    max_curvature_inv_m: float,
    transition_length_m: float,
    sample_spacing_m: float = 2.0,
    collinear_tolerance_m: float = 1e-3,
    min_straight_length_m: float = 10.0,
) -> SmoothedRoute:
    """Replace polyline corners with symmetric G2 clothoid-arc-clothoid fillets.

    Each fillet starts and ends with zero curvature. The transition ramps have
    constant curvature rate, and a circular segment fills any remaining turn.
    The original route endpoints and straight-segment tangents are preserved.
    """
    if len(coordinates) < 2:
        raise ValueError("route must contain at least two coordinates")

    points: list[Point2D] = []
    for point in coordinates:
        if len(point) != 2 or not all(isfinite(float(value)) for value in point):
            raise ValueError("route coordinates must be finite 2D points")
        points.append((float(point[0]), float(point[1])))

    for name, value in (
        ("max_curvature_inv_m", max_curvature_inv_m),
        ("transition_length_m", transition_length_m),
        ("sample_spacing_m", sample_spacing_m),
        ("collinear_tolerance_m", collinear_tolerance_m),
        ("min_straight_length_m", min_straight_length_m),
    ):
        if not isfinite(float(value)):
            raise ValueError(f"{name} must be finite")
    if max_curvature_inv_m <= 0.0:
        raise ValueError("max_curvature_inv_m must be positive")
    if transition_length_m <= 0.0 or sample_spacing_m <= 0.0:
        raise ValueError("transition_length_m and sample_spacing_m must be positive")
    if collinear_tolerance_m < 0.0 or min_straight_length_m < 0.0:
        raise ValueError("collinear tolerance and minimum straight length must be non-negative")

    for first, second in zip(points, points[1:]):
        length = hypot(second[0] - first[0], second[1] - first[1])
        if length <= 1e-9:
            raise ValueError("route must not contain duplicate consecutive points")

    points = _collapse_collinear_points(
        points, tolerance_m=collinear_tolerance_m
    )
    segment_lengths: list[float] = []
    segment_courses: list[float] = []
    for first, second in zip(points, points[1:]):
        delta_east = second[0] - first[0]
        delta_north = second[1] - first[1]
        segment_lengths.append(hypot(delta_east, delta_north))
        segment_courses.append(atan2(delta_north, delta_east))

    corners: list[dict[str, Any]] = []
    for index in range(1, len(points) - 1):
        incoming = (
            (points[index][0] - points[index - 1][0])
            / segment_lengths[index - 1],
            (points[index][1] - points[index - 1][1])
            / segment_lengths[index - 1],
        )
        outgoing = (
            (points[index + 1][0] - points[index][0])
            / segment_lengths[index],
            (points[index + 1][1] - points[index][1])
            / segment_lengths[index],
        )
        cross = incoming[0] * outgoing[1] - incoming[1] * outgoing[0]
        dot = incoming[0] * outgoing[0] + incoming[1] * outgoing[1]
        turn_angle = atan2(cross, dot)
        if abs(turn_angle) <= 1e-8:
            continue
        if abs(turn_angle) >= pi - 1e-2:
            raise ValueError(
                f"near-reversal at route vertex {index} cannot be filleted safely"
            )

        local = _integrate_symmetric_clothoid(
            turn_angle,
            max_curvature_inv_m=max_curvature_inv_m,
            transition_length_m=transition_length_m,
            sample_spacing_m=sample_spacing_m,
        )
        (
            local_east,
            local_north,
            local_headings,
            local_curvatures,
            local_curvature_rates,
            local_arc_lengths,
            fillet_length,
            circular_length,
        ) = local

        bisector = 0.5 * turn_angle
        endpoint_east = local_east[-1]
        endpoint_north = local_north[-1]
        along_bisector = (
            endpoint_east * cos(bisector)
            + endpoint_north * sin(bisector)
        )
        across_bisector = (
            -endpoint_east * sin(bisector)
            + endpoint_north * cos(bisector)
        )
        if abs(across_bisector) > 1e-3 or along_bisector <= 0.0:
            raise RuntimeError(
                "symmetric clothoid integration did not produce a symmetric endpoint"
            )
        setback = along_bisector / (2.0 * cos(abs(turn_angle) / 2.0))
        corners.append(
            {
                "index": index,
                "incoming": incoming,
                "outgoing": outgoing,
                "turn_angle": turn_angle,
                "east": local_east,
                "north": local_north,
                "headings": local_headings,
                "curvatures": local_curvatures,
                "curvature_rates": local_curvature_rates,
                "arc_lengths": local_arc_lengths,
                "fillet_length": fillet_length,
                "circular_length": circular_length,
                "setback": setback,
            }
        )

    setback_by_vertex = {
        int(corner["index"]): float(corner["setback"])
        for corner in corners
    }
    for segment_index, segment_length in enumerate(segment_lengths):
        used_length = (
            setback_by_vertex.get(segment_index, 0.0)
            + setback_by_vertex.get(segment_index + 1, 0.0)
        )
        remaining_length = segment_length - used_length
        if remaining_length < min_straight_length_m - 1e-9:
            raise ValueError(
                f"clothoid fillets overlap on segment {segment_index}: "
                f"remaining straight length {remaining_length:.3f} m"
            )

    output_coordinates: list[Point2D] = [points[0]]
    output_headings = [segment_courses[0]]
    output_curvatures = [0.0]
    output_curvature_rates = [0.0]
    output_arc_lengths = [0.0]

    def append_point(
        point: Point2D,
        heading: float,
        curvature: float,
        curvature_rate: float,
    ) -> None:
        previous = output_coordinates[-1]
        distance = hypot(point[0] - previous[0], point[1] - previous[1])
        if distance <= 1e-9:
            output_headings[-1] = float(heading)
            output_curvatures[-1] = float(curvature)
            output_curvature_rates[-1] = float(curvature_rate)
            return
        output_coordinates.append((float(point[0]), float(point[1])))
        output_headings.append(float(heading))
        output_curvatures.append(float(curvature))
        output_curvature_rates.append(float(curvature_rate))
        output_arc_lengths.append(output_arc_lengths[-1] + distance)

    design_length = (
        sum(segment_lengths)
        - 2.0 * sum(float(corner["setback"]) for corner in corners)
        + sum(float(corner["fillet_length"]) for corner in corners)
    )

    for corner in corners:
        index = int(corner["index"])
        vertex = points[index]
        incoming = corner["incoming"]
        outgoing = corner["outgoing"]
        setback = float(corner["setback"])
        start = (
            vertex[0] - setback * incoming[0],
            vertex[1] - setback * incoming[1],
        )
        end = (
            vertex[0] + setback * outgoing[0],
            vertex[1] + setback * outgoing[1],
        )
        incoming_heading = atan2(incoming[1], incoming[0])
        rotation_cos = cos(incoming_heading)
        rotation_sin = sin(incoming_heading)
        append_point(start, incoming_heading, 0.0, 0.0)

        sample_count = len(corner["arc_lengths"])
        for sample_index in range(1, sample_count):
            local_east = float(corner["east"][sample_index])
            local_north = float(corner["north"][sample_index])
            east = (
                start[0]
                + rotation_cos * local_east
                - rotation_sin * local_north
            )
            north = (
                start[1]
                + rotation_sin * local_east
                + rotation_cos * local_north
            )
            if sample_index == sample_count - 1:
                endpoint_error = hypot(east - end[0], north - end[1])
                if endpoint_error > 1e-3:
                    raise RuntimeError(
                        f"clothoid endpoint mismatch {endpoint_error:.6f} m"
                    )
                east, north = end
            append_point(
                (east, north),
                incoming_heading + float(corner["headings"][sample_index]),
                float(corner["curvatures"][sample_index]),
                float(corner["curvature_rates"][sample_index]),
            )

    append_point(points[-1], segment_courses[-1], 0.0, 0.0)
    max_curvature_rate = (
        max_curvature_inv_m / transition_length_m if corners else 0.0
    )
    max_chord_error = (
        max_curvature_inv_m * sample_spacing_m * sample_spacing_m / 8.0
        if corners
        else 0.0
    )

    return SmoothedRoute(
        coordinates=tuple(output_coordinates),
        headings_rad=tuple(output_headings),
        curvature_inv_m=tuple(output_curvatures),
        curvature_rate_inv_m2=tuple(output_curvature_rates),
        arc_lengths_m=tuple(output_arc_lengths),
        turn_angles_rad=tuple(
            float(corner["turn_angle"]) for corner in corners
        ),
        setbacks_m=tuple(float(corner["setback"]) for corner in corners),
        design_length_m=float(design_length),
        max_abs_curvature_inv_m=(
            float(max_curvature_inv_m) if corners else 0.0
        ),
        max_abs_curvature_rate_inv_m2=float(max_curvature_rate),
        max_chord_error_m=float(max_chord_error),
    )


def validate_smoothed_route_in_safe_water(
    route: SmoothedRoute,
    navigable_geometry: Any,
    *,
    numerical_margin_m: float = 1e-3,
) -> dict[str, float | bool]:
    """Conservatively check the sampled curve envelope against pre-buffered safe water.

    The numerical envelope accounts only for the maximum chord approximation
    error. It is not an additional vessel-hull or navigation safety buffer.
    """
    if navigable_geometry is None or navigable_geometry.is_empty:
        raise ValueError("navigable_geometry must be non-empty")
    if not navigable_geometry.is_valid:
        raise ValueError("navigable_geometry must be valid")
    if not isfinite(float(numerical_margin_m)) or numerical_margin_m < 0.0:
        raise ValueError("numerical_margin_m must be finite and non-negative")

    line = LineString(route.coordinates)
    if line.is_empty or not line.is_valid:
        raise ValueError("smoothed route must be a valid non-empty LineString")
    if not navigable_geometry.covers(line):
        raise ValueError("smoothed route leaves the pre-buffered safe-water geometry")

    chord_error = float(route.max_chord_error_m)
    envelope_margin = chord_error + float(numerical_margin_m)
    envelope = (
        line.buffer(envelope_margin, quad_segs=32)
        if envelope_margin > 0.0
        else line
    )
    if not navigable_geometry.covers(envelope):
        raise ValueError(
            "smoothed route's conservative discretization envelope leaves "
            "the pre-buffered safe-water geometry"
        )

    sampled_clearance = float(line.distance(navigable_geometry.boundary))
    conservative_clearance = sampled_clearance - chord_error
    if conservative_clearance <= 0.0:
        raise ValueError(
            "smoothed route has no positive conservative safe-water clearance"
        )

    return {
        "sampled_minimum_boundary_clearance_m": sampled_clearance,
        "conservative_minimum_boundary_clearance_m": conservative_clearance,
        "chord_approximation_error_bound_m": chord_error,
        "numerical_envelope_margin_m": envelope_margin,
        "safe_water_covered": True,
    }
