"""Conservative depth-bin selection for chart-derived safe-water masks."""

from __future__ import annotations

from collections.abc import Mapping
from math import isfinite
from typing import Any


def select_depth_bin(available_depth_bins_m, required_depth_m: float) -> int:
    """Choose the shallowest available chart bin at least as deep as required."""
    required = float(required_depth_m)
    if not isfinite(required) or required < 0:
        raise ValueError("required_depth_m must be finite and non-negative")
    bins: set[int] = set()
    for value in available_depth_bins_m:
        numeric = float(value)
        if numeric.is_integer() and numeric >= 0:
            bins.add(int(numeric))
    ordered = sorted(bins)
    if not ordered:
        raise ValueError("No valid seabed depth bins are available")
    for depth_bin in ordered:
        if depth_bin >= required:
            return depth_bin
    raise ValueError(
        f"No chart depth bin is deep enough for required depth {required:g} m; "
        f"available bins are {ordered}"
    )


def safe_water_geometry(
    seabed_by_depth: Mapping[int, Any],
    required_depth_m: float,
) -> tuple[Any, int]:
    """Return the selected upstream seabed geometry and its depth threshold."""
    if not seabed_by_depth:
        raise ValueError("seabed_by_depth must not be empty")
    selected = select_depth_bin(seabed_by_depth.keys(), required_depth_m)
    geometry = seabed_by_depth[selected]
    if geometry is None or geometry.is_empty:
        raise ValueError(f"Safe-water geometry for depth bin {selected} m is empty")
    return geometry, selected
