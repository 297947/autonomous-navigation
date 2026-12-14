"""Rasterize a local-ENU navigable polygon into a conservative occupancy grid."""

from __future__ import annotations

from dataclasses import dataclass
from math import floor, isfinite
from typing import Any


@dataclass(frozen=True)
class OccupancyGrid:
    """Rows increase North from the lower-left ENU origin."""

    occupancy: list[list[bool]]
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    width_cells: int
    height_cells: int
    bounds_m: tuple[float, float, float, float]

    @property
    def free_cell_count(self) -> int:
        return sum(not blocked for row in self.occupancy for blocked in row)


def build_occupancy_grid(
    navigable_geometry: Any,
    bounds_m: tuple[float, float, float, float],
    resolution_m: float,
) -> OccupancyGrid:
    """Mark a cell free only if its entire square is covered by navigable water."""
    try:
        from shapely.geometry import box
        from shapely.prepared import prep
    except ImportError as exc:
        raise ImportError("build_occupancy_grid requires shapely") from exc

    resolution = float(resolution_m)
    if not isfinite(resolution) or resolution <= 0:
        raise ValueError("resolution_m must be finite and positive")
    if navigable_geometry is None or navigable_geometry.is_empty:
        raise ValueError("navigable_geometry must be non-empty")
    if not navigable_geometry.is_valid:
        raise ValueError("navigable_geometry must be valid")
    if len(bounds_m) != 4:
        raise ValueError("bounds_m must be (min_x, min_y, max_x, max_y)")

    xmin, ymin, xmax, ymax = map(float, bounds_m)
    if not all(isfinite(value) for value in (xmin, ymin, xmax, ymax)):
        raise ValueError("bounds_m values must be finite")
    if xmax <= xmin or ymax <= ymin:
        raise ValueError("bounds_m must have positive width and height")

    width = floor((xmax - xmin) / resolution)
    height = floor((ymax - ymin) / resolution)
    if width < 1 or height < 1:
        raise ValueError("Grid resolution is larger than the requested bounds")

    prepared = prep(navigable_geometry)
    occupancy: list[list[bool]] = []
    for iy in range(height):
        y0 = ymin + iy * resolution
        row: list[bool] = []
        for ix in range(width):
            x0 = xmin + ix * resolution
            cell = box(x0, y0, x0 + resolution, y0 + resolution)
            row.append(not prepared.covers(cell))
        occupancy.append(row)

    grid = OccupancyGrid(
        occupancy=occupancy,
        resolution_m=resolution,
        origin_x_m=xmin,
        origin_y_m=ymin,
        width_cells=width,
        height_cells=height,
        bounds_m=(xmin, ymin, xmin + width * resolution, ymin + height * resolution),
    )
    if grid.free_cell_count == 0:
        raise ValueError("Occupancy grid contains no fully navigable cells")
    return grid
