"""Conservative ship-clearance buffering of chart-derived unsafe regions."""

from __future__ import annotations

from math import hypot, isfinite
from typing import Any


def conservative_clearance_radius_m(
    length_m: float,
    beam_m: float,
    safety_margin_m: float,
) -> float:
    """Circumscribed-circle radius of a rectangular hull plus safety margin."""
    length, beam, margin = map(float, (length_m, beam_m, safety_margin_m))
    if not all(isfinite(value) for value in (length, beam, margin)):
        raise ValueError("Ship dimensions and safety margin must be finite")
    if length <= 0 or beam <= 0 or margin < 0:
        raise ValueError(
            "Ship dimensions must be positive and safety margin non-negative"
        )
    return 0.5 * hypot(length, beam) + margin


def build_navigable_geometry(
    safe_water_geometry: Any,
    land_geometry: Any,
    shore_geometry: Any,
    extent_geometry: Any,
    clearance_radius_m: float,
) -> tuple[Any, Any]:
    """Buffer unsafe, shallow and unmapped areas out of the charted safe-water area."""
    try:
        from shapely.ops import unary_union
    except ImportError as exc:
        raise ImportError("build_navigable_geometry requires shapely") from exc

    clearance = float(clearance_radius_m)
    if not isfinite(clearance) or clearance < 0:
        raise ValueError("clearance_radius_m must be finite and non-negative")
    if safe_water_geometry is None or safe_water_geometry.is_empty:
        raise ValueError("safe_water_geometry must be non-empty")
    if extent_geometry is None or extent_geometry.is_empty:
        raise ValueError("extent_geometry must be non-empty")

    safe_water = safe_water_geometry.intersection(extent_geometry)
    if safe_water.is_empty:
        raise ValueError("Safe-water geometry does not intersect the ENC extent")

    unsafe_parts = [extent_geometry.difference(safe_water)]
    for geometry in (land_geometry, shore_geometry):
        if geometry is not None and not geometry.is_empty:
            unsafe_parts.append(geometry.intersection(extent_geometry))
    blocked = unary_union(unsafe_parts).buffer(clearance)
    navigable = safe_water.difference(blocked)
    if not navigable.is_valid:
        navigable = navigable.buffer(0)
    if navigable.is_empty:
        raise ValueError(
            "No navigable area remains after applying the ship-clearance buffer"
        )
    return navigable, blocked
