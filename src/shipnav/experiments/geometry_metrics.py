"""Signed geometric safety metrics for sampled MMG trajectory centrelines.

The navigable geometry passed to this module is already clearance-buffered for
the benchmark hull. This module never applies another hull buffer.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping
from typing import Any

import numpy as np
import shapely
from shapely.geometry import Point


def _point_xy(point: Mapping[str, Any] | tuple[float, float]) -> tuple[float, float]:
    if isinstance(point, Mapping):
        x = float(point["east_m"])
        y = float(point["north_m"])
    else:
        x, y = map(float, point)
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("trajectory coordinates must be finite")
    return x, y


def signed_geometry_clearance(
    point: tuple[float, float] | Any,
    navigable_geometry: Any,
    *,
    boundary_tolerance_m: float = 1e-9,
) -> float:
    """Return positive clearance inside, zero on boundary, negative outside.

    navigable_geometry must be the final safe-water geometry, including the
    hull-clearance buffer already applied by the ENC preprocessing pipeline.
    """
    if navigable_geometry is None or navigable_geometry.is_empty:
        raise ValueError("navigable_geometry must be non-empty")
    if not navigable_geometry.is_valid:
        raise ValueError("navigable_geometry must be valid")
    if not math.isfinite(boundary_tolerance_m) or boundary_tolerance_m < 0:
        raise ValueError("boundary_tolerance_m must be finite and non-negative")

    geometry_point = point if isinstance(point, Point) else Point(_point_xy(point))
    boundary_distance = float(navigable_geometry.boundary.distance(geometry_point))
    if boundary_distance <= boundary_tolerance_m:
        return 0.0
    if navigable_geometry.contains(geometry_point):
        return boundary_distance
    return -float(geometry_point.distance(navigable_geometry))


def _line_parts(geometry: Any) -> Iterable[Any]:
    """Yield non-empty LineString components from a Shapely overlay result."""
    if geometry is None or geometry.is_empty:
        return
    if geometry.geom_type in {"LineString", "LinearRing"}:
        if geometry.length > 0:
            yield geometry
        return
    if hasattr(geometry, "geoms"):
        for part in geometry.geoms:
            yield from _line_parts(part)


def _sample_line(line: Any, max_spacing_m: float) -> Iterable[Any]:
    """Sample a line, always including an interior sample for short excursions."""
    length = float(line.length)
    if length <= 0:
        return
    intervals = max(2, int(math.ceil(length / max_spacing_m)))
    for index in range(intervals + 1):
        yield line.interpolate(length * index / intervals)


def measure_trajectory_geometry(
    trajectory: list[Mapping[str, Any]],
    navigable_geometry: Any,
    *,
    max_sample_spacing_m: float = 0.25,
    boundary_tolerance_m: float = 1e-9,
) -> tuple[dict[str, float | int | None], list[dict[str, float]]]:
    """Measure a piecewise-linear sampled centreline against safe-water geometry.

    Segment outside lengths are exact Shapely line-difference lengths. Outside
    duration assumes linear time parameterization along each sampled chord.
    Maximum excursion depth on an outside chord is estimated by deterministic
    sampling at no more than max_sample_spacing_m (with at least one interior
    sample per outside component). For fully covered chords, minimum clearance
    to the geometry boundary is exact for the chord.

    trajectory must be time-ordered and contain east_m, north_m and time_s.
    The function evaluates the sampled polyline, not an unsampled continuous
    MMG curve or the ship's oriented swept hull. Vectorized Shapely operations
    keep offline processing of large archived campaigns tractable.
    """
    if navigable_geometry is None or navigable_geometry.is_empty:
        raise ValueError("navigable_geometry must be non-empty")
    if not navigable_geometry.is_valid:
        raise ValueError("navigable_geometry must be valid")
    if not math.isfinite(max_sample_spacing_m) or max_sample_spacing_m <= 0:
        raise ValueError("max_sample_spacing_m must be finite and positive")
    if not math.isfinite(boundary_tolerance_m) or boundary_tolerance_m < 0:
        raise ValueError("boundary_tolerance_m must be finite and non-negative")

    if not trajectory:
        empty: dict[str, float | int | None] = {
            "min_signed_buffer_clearance_m": None,
            "max_outside_excursion_depth_m": 0.0,
            "total_unsafe_segment_length_m": 0.0,
            "unsafe_segment_count": 0,
            "unsafe_duration_s": 0.0,
            "first_violation_time_s": None,
            "min_in_water_clearance_m": None,
            "trajectory_interval_count": 0,
            "geometry_sample_spacing_m": max_sample_spacing_m,
        }
        return empty, []

    coordinates = np.asarray([_point_xy(row) for row in trajectory], dtype=float)
    times = np.asarray([float(row["time_s"]) for row in trajectory], dtype=float)
    if not np.all(np.isfinite(times)):
        raise ValueError("trajectory time_s values must be finite")
    if len(times) > 1 and not np.all(np.diff(times) > 0):
        raise ValueError("trajectory time_s values must be strictly increasing")

    boundary = navigable_geometry.boundary
    points = shapely.points(coordinates)
    point_boundary_distances = np.asarray(shapely.distance(points, boundary), dtype=float)
    inside = np.asarray(shapely.contains(navigable_geometry, points), dtype=bool)
    on_boundary = point_boundary_distances <= boundary_tolerance_m
    point_clearances = point_boundary_distances.copy()
    point_clearances[~inside & ~on_boundary] = -np.asarray(
        shapely.distance(points[~inside & ~on_boundary], navigable_geometry), dtype=float
    )
    point_clearances[on_boundary] = 0.0

    in_water_distances = point_boundary_distances[inside]
    min_in_water_clearance = (
        float(np.min(in_water_distances)) if in_water_distances.size else None
    )
    point_metrics: list[dict[str, float]] = [
        {
            "signed_buffer_clearance_m": float(clearance),
            "outside_segment_length_m": 0.0,
            "outside_segment_duration_s": 0.0,
            "outside_excursion_depth_m": 0.0,
        }
        for clearance in point_clearances
    ]

    min_signed_clearance = float(np.min(point_clearances))
    max_excursion_depth = max(0.0, -min_signed_clearance)
    total_outside_length = 0.0
    unsafe_segment_count = 0
    unsafe_duration = 0.0
    first_violation_time: float | None = None

    if len(coordinates) > 1:
        segment_coordinates = np.stack((coordinates[:-1], coordinates[1:]), axis=1)
        segments = shapely.linestrings(segment_coordinates)
        segment_lengths = np.asarray(shapely.length(segments), dtype=float)
        delta_times = np.diff(times)
        nonzero = segment_lengths > 0
        covered = np.zeros(len(segments), dtype=bool)
        covered[nonzero] = np.asarray(
            shapely.covers(navigable_geometry, segments[nonzero]), dtype=bool
        )

        if np.any(covered):
            covered_clearances = np.asarray(
                shapely.distance(segments[covered], boundary), dtype=float
            )
            min_signed_clearance = min(
                min_signed_clearance, float(np.min(covered_clearances))
            )

        outside_indices = np.flatnonzero(nonzero & ~covered)
        if outside_indices.size:
            outside_geometries = shapely.difference(
                segments[outside_indices], navigable_geometry
            )
            outside_lengths = np.asarray(shapely.length(outside_geometries), dtype=float)
            for local_index, segment_index in enumerate(outside_indices):
                outside_length = float(outside_lengths[local_index])
                if outside_length <= 0.0:
                    min_signed_clearance = min(min_signed_clearance, 0.0)
                    continue

                unsafe_segment_count += 1
                total_outside_length += outside_length
                segment_length = float(segment_lengths[segment_index])
                delta_t = float(delta_times[segment_index])
                outside_duration = delta_t * outside_length / segment_length
                unsafe_duration += outside_duration
                point_metrics[segment_index + 1]["outside_segment_length_m"] = outside_length
                point_metrics[segment_index + 1]["outside_segment_duration_s"] = outside_duration

                outside_geometry = outside_geometries[local_index]
                segment = segments[segment_index]
                segment_first_violation: float | None = None
                segment_max_depth = 0.0
                for outside_line in _line_parts(outside_geometry):
                    for endpoint in (outside_line.coords[0], outside_line.coords[-1]):
                        distance_along = float(segment.project(Point(endpoint)))
                        if (
                            segment_first_violation is None
                            or distance_along < segment_first_violation
                        ):
                            segment_first_violation = distance_along
                    for sample_point in _sample_line(outside_line, max_sample_spacing_m):
                        clearance = signed_geometry_clearance(
                            sample_point,
                            navigable_geometry,
                            boundary_tolerance_m=boundary_tolerance_m,
                        )
                        segment_max_depth = max(
                            segment_max_depth, max(0.0, -clearance)
                        )

                point_metrics[segment_index + 1][
                    "outside_excursion_depth_m"
                ] = segment_max_depth
                max_excursion_depth = max(max_excursion_depth, segment_max_depth)
                min_signed_clearance = min(min_signed_clearance, -segment_max_depth)

                if segment_first_violation is not None:
                    violation_time = times[segment_index] + delta_t * (
                        segment_first_violation / segment_length
                    )
                    if (
                        first_violation_time is None
                        or violation_time < first_violation_time
                    ):
                        first_violation_time = float(violation_time)

    if first_violation_time is None:
        outside_point_indices = np.flatnonzero(point_clearances < 0)
        if outside_point_indices.size:
            first_violation_time = float(times[int(outside_point_indices[0])])

    metrics: dict[str, float | int | None] = {
        "min_signed_buffer_clearance_m": min_signed_clearance,
        "max_outside_excursion_depth_m": max_excursion_depth,
        "total_unsafe_segment_length_m": total_outside_length,
        "unsafe_segment_count": unsafe_segment_count,
        "unsafe_duration_s": unsafe_duration,
        "first_violation_time_s": first_violation_time,
        "min_in_water_clearance_m": min_in_water_clearance,
        "trajectory_interval_count": max(0, len(trajectory) - 1),
        "geometry_sample_spacing_m": max_sample_spacing_m,
    }
    return metrics, point_metrics
