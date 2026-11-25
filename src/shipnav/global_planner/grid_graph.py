"""Convert a metric occupancy grid into a directed NetworkX navigation graph."""
from __future__ import annotations

from collections.abc import Callable
from math import hypot

import networkx as nx

GridCell = tuple[int, int]
RiskCost = Callable[[GridCell, GridCell], float]

_NEIGHBORS_4 = ((1, 0), (0, 1), (-1, 0), (0, -1))
_NEIGHBORS_8 = (
    (1, 0), (1, 1), (0, 1), (-1, 1),
    (-1, 0), (-1, -1), (0, -1), (1, -1),
)


def grid_cell_to_world(
    cell: GridCell,
    resolution_m: float,
    origin_x_m: float = 0.0,
    origin_y_m: float = 0.0,
) -> tuple[float, float]:
    """Return cell centre in local ENU metres; origin is the lower-left corner."""
    ix, iy = cell
    return (
        origin_x_m + (ix + 0.5) * resolution_m,
        origin_y_m + (iy + 0.5) * resolution_m,
    )


def world_to_grid_cell(
    x_east_m: float,
    y_north_m: float,
    resolution_m: float,
    origin_x_m: float = 0.0,
    origin_y_m: float = 0.0,
) -> GridCell:
    """Map local ENU coordinates to the containing grid cell."""
    if resolution_m <= 0:
        raise ValueError("resolution_m must be positive")
    return (
        int((x_east_m - origin_x_m) // resolution_m),
        int((y_north_m - origin_y_m) // resolution_m),
    )


def occupancy_grid_to_digraph(
    occupancy: list[list[bool]],
    resolution_m: float,
    *,
    origin_x_m: float = 0.0,
    origin_y_m: float = 0.0,
    connectivity: int = 8,
    allow_diagonal_corner_cutting: bool = False,
    risk_cost: RiskCost | None = None,
) -> nx.DiGraph:
    """Build a directed metric graph from a bool occupancy grid.

    `occupancy[y][x] == True` means blocked. Grid x increases East; y increases
    North. Nodes are integer cell indices with metric x_m/y_m attributes. Edge
    cost is distance in metres plus an optional non-negative risk penalty.
    """
    if not occupancy or not occupancy[0]:
        raise ValueError("occupancy grid must be non-empty")
    if resolution_m <= 0:
        raise ValueError("resolution_m must be positive")
    if connectivity not in (4, 8):
        raise ValueError("connectivity must be either 4 or 8")
    width = len(occupancy[0])
    if any(len(row) != width for row in occupancy):
        raise ValueError("occupancy grid rows must have equal width")

    height = len(occupancy)
    neighbors = _NEIGHBORS_4 if connectivity == 4 else _NEIGHBORS_8
    graph = nx.DiGraph()

    for iy in range(height):
        for ix in range(width):
            if occupancy[iy][ix]:
                continue
            x_m, y_m = grid_cell_to_world(
                (ix, iy), resolution_m, origin_x_m, origin_y_m
            )
            graph.add_node((ix, iy), x_m=x_m, y_m=y_m, grid_x=ix, grid_y=iy)

    for ix, iy in graph.nodes:
        for dx, dy in neighbors:
            next_cell = (ix + dx, iy + dy)
            jx, jy = next_cell
            if not (0 <= jx < width and 0 <= jy < height):
                continue
            if occupancy[jy][jx]:
                continue
            if dx != 0 and dy != 0 and not allow_diagonal_corner_cutting:
                if occupancy[iy][jx] or occupancy[jy][ix]:
                    continue

            distance_m = resolution_m * hypot(dx, dy)
            penalty = 0.0 if risk_cost is None else float(risk_cost((ix, iy), next_cell))
            if penalty < 0:
                raise ValueError("risk_cost must return a non-negative penalty")
            graph.add_edge(
                (ix, iy), next_cell,
                distance_m=distance_m,
                risk_penalty=penalty,
                cost=distance_m + penalty,
            )
    return graph
