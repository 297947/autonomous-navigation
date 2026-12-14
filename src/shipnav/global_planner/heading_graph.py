"""Heading-augmented graph construction for discrete ship route planning.

Discrete course-bin constraints are a search-space approximation. They do not replace
continuous MMG maneuverability checks, rudder dynamics, or swept-volume collision checks.
"""
from __future__ import annotations

from collections.abc import Callable, Sequence
from math import atan2, hypot, isfinite, pi
from typing import TypeAlias

import networkx as nx

GridCell: TypeAlias = tuple[int, int]
HeadingState: TypeAlias = tuple[int, int, int]
RiskCost: TypeAlias = Callable[[GridCell, GridCell], float]


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle_rad + pi) % (2.0 * pi) - pi


def _nearest_heading_bin(angle: float, bins: Sequence[float]) -> int:
    return min(range(len(bins)), key=lambda i: abs(wrap_angle(angle - bins[i])))


def _node_xy(graph: nx.DiGraph, node) -> tuple[float, float]:
    attrs = graph.nodes[node]
    if "x_m" in attrs and "y_m" in attrs:
        return float(attrs["x_m"]), float(attrs["y_m"])
    if "x" in attrs and "y" in attrs:
        return float(attrs["x"]), float(attrs["y"])
    if "pos" in attrs and len(attrs["pos"]) == 2:
        return float(attrs["pos"][0]), float(attrs["pos"][1])
    if isinstance(node, tuple) and len(node) == 2:
        return float(node[0]), float(node[1])
    raise ValueError(f"Node {node!r} has no x/y or pos coordinates")


def build_heading_state_graph(
    occupancy: list[list[bool]],
    start: GridCell,
    goal: GridCell,
    initial_heading_rad: float,
    *,
    heading_bins: int = 16,
    max_heading_change_bins: int = 2,
    turn_penalty: float = 0.25,
    risk_cost: RiskCost | None = None,
) -> tuple[nx.DiGraph, HeadingState, tuple[str, GridCell]]:
    """Build a grid graph with states (grid_x, grid_y, heading_bin).

    `occupancy[y][x] == True` means blocked. Edge costs are in grid-cell units,
    not metres; apply map resolution when constructing a metric navigation graph.
    """
    if not occupancy or not occupancy[0]:
        raise ValueError("occupancy grid must be non-empty")
    width = len(occupancy[0])
    if any(len(row) != width for row in occupancy):
        raise ValueError("occupancy grid rows must have equal width")
    height = len(occupancy)
    if heading_bins < 4:
        raise ValueError("heading_bins must be >= 4")
    if not 0 <= max_heading_change_bins < heading_bins // 2:
        raise ValueError("max_heading_change_bins must be in [0, heading_bins//2)")
    if turn_penalty < 0:
        raise ValueError("turn_penalty must be non-negative")

    def in_bounds(cell: GridCell) -> bool:
        x, y = cell
        return 0 <= x < width and 0 <= y < height

    for name, cell in (("start", start), ("goal", goal)):
        if not in_bounds(cell):
            raise ValueError(f"{name} cell is outside occupancy grid")
        if occupancy[cell[1]][cell[0]]:
            raise ValueError(f"{name} cell is blocked")

    def angle_to_bin(angle: float) -> int:
        return int(round((angle % (2.0 * pi)) * heading_bins / (2.0 * pi))) % heading_bins

    start_state: HeadingState = (
        start[0], start[1], angle_to_bin(float(initial_heading_rad))
    )
    goal_sink = ("GOAL", goal)
    graph = nx.DiGraph()
    graph.add_node(start_state)
    graph.add_node(goal_sink)
    neighbors = (
        (1, 0), (1, 1), (0, 1), (-1, 1),
        (-1, 0), (-1, -1), (0, -1), (1, -1),
    )
    frontier: list[HeadingState] = [start_state]
    visited: set[HeadingState] = set()

    while frontier:
        state = frontier.pop()
        if state in visited:
            continue
        visited.add(state)
        x, y, old_heading = state
        if (x, y) == goal:
            graph.add_edge(state, goal_sink, cost=0.0)
            continue

        for dx, dy in neighbors:
            next_cell = (x + dx, y + dy)
            if not in_bounds(next_cell) or occupancy[next_cell[1]][next_cell[0]]:
                continue
            new_heading = angle_to_bin(atan2(dy, dx))
            raw_delta = abs(new_heading - old_heading)
            turn_bins = min(raw_delta, heading_bins - raw_delta)
            if turn_bins > max_heading_change_bins:
                continue
            risk = 0.0 if risk_cost is None else float(risk_cost((x, y), next_cell))
            if risk < 0:
                raise ValueError("risk_cost must return a non-negative value")
            turn_rad = turn_bins * (2.0 * pi / heading_bins)
            next_state: HeadingState = (next_cell[0], next_cell[1], new_heading)
            graph.add_edge(
                state,
                next_state,
                cost=hypot(dx, dy) + turn_penalty * turn_rad + risk,
                distance=hypot(dx, dy),
                turn_rad=turn_rad,
                risk_cost=risk,
            )
            if next_state not in visited:
                frontier.append(next_state)

    if not any(
        isinstance(node, tuple) and len(node) == 3 and node[:2] == goal
        for node in graph
    ):
        raise nx.NetworkXNoPath(f"goal {goal} is unreachable under heading constraints")
    return graph, start_state, goal_sink


def euclidean_grid_heuristic(node, goal) -> float:
    """Admissible Euclidean lower bound for the occupancy-grid state graph."""
    if isinstance(node, tuple) and node and node[0] == "GOAL":
        return 0.0
    if isinstance(goal, tuple) and len(goal) == 2 and goal[0] == "GOAL":
        gx, gy = goal[1]
    else:
        gx, gy = goal[0], goal[1]
    return hypot(float(gx - node[0]), float(gy - node[1]))


def _build_graph_heading_expansion(
    graph: nx.DiGraph,
    source,
    target,
    initial_heading_rad: float,
    heading_bins_rad: Sequence[float],
    max_heading_change_rad: float,
    turn_penalty_per_rad: float,
    weight: str,
):
    """Expand a directed metric graph into (base_node, heading_bin) states."""
    bins = [float(value) for value in heading_bins_rad]
    if len(bins) < 2:
        raise ValueError("At least two heading bins are required")
    if not all(isfinite(value) for value in bins):
        raise ValueError("heading_bins_rad values must be finite")
    normalized_bins = {round(value % (2.0 * pi), 10) for value in bins}
    if len(normalized_bins) != len(bins):
        raise ValueError("heading_bins_rad must not contain duplicate angles")
    if (
        not isfinite(float(initial_heading_rad))
        or not isfinite(float(max_heading_change_rad))
        or not isfinite(float(turn_penalty_per_rad))
        or not 0.0 <= max_heading_change_rad <= pi
        or turn_penalty_per_rad < 0
    ):
        raise ValueError(
            "Initial heading and turn penalty must be finite; heading limit must be in [0, pi]"
        )
    if source not in graph or target not in graph:
        raise nx.NodeNotFound("Source or target node is absent from the navigation graph")

    start_index = _nearest_heading_bin(initial_heading_rad, bins)
    expanded = nx.DiGraph()
    start_state = (source, start_index)
    sink = ("__GOAL__", target)
    frontier, visited = [start_state], set()

    while frontier:
        state = frontier.pop()
        if state in visited:
            continue
        visited.add(state)
        node, old_index = state
        if node == target:
            expanded.add_edge(state, sink, cost=0.0)
            continue

        for neighbor in graph.successors(node):
            x1, y1 = _node_xy(graph, node)
            x2, y2 = _node_xy(graph, neighbor)
            course = atan2(y2 - y1, x2 - x1)
            new_index = _nearest_heading_bin(course, bins)
            delta = abs(wrap_angle(bins[new_index] - bins[old_index]))
            if delta > max_heading_change_rad + 1e-9:
                continue
            edge_cost = float(graph.edges[node, neighbor].get(weight, 1.0))
            if not isfinite(edge_cost) or edge_cost < 0:
                raise ValueError("Graph edge costs must be finite and non-negative")
            next_state = (neighbor, new_index)
            expanded.add_edge(
                state,
                next_state,
                cost=edge_cost + turn_penalty_per_rad * delta,
                base_edge_cost=edge_cost,
                turn_rad=delta,
            )
            if next_state not in visited:
                frontier.append(next_state)

    if sink not in expanded:
        raise nx.NetworkXNoPath("No route satisfies the discrete heading constraints")
    return expanded, start_state, sink


def _metric_cost_per_metre_lower_bound(
    graph: nx.DiGraph,
    weight: str,
) -> float:
    """Return an admissible lower bound on graph cost per metre travelled."""
    ratios: list[float] = []
    for source, target, attributes in graph.edges(data=True):
        x1, y1 = _node_xy(graph, source)
        x2, y2 = _node_xy(graph, target)
        distance_m = hypot(x2 - x1, y2 - y1)
        edge_cost = float(attributes.get(weight, 1.0))
        if not isfinite(edge_cost) or edge_cost < 0:
            raise ValueError("Graph edge costs must be finite and non-negative")
        if distance_m > 1e-12:
            ratios.append(edge_cost / distance_m)
    return min(ratios, default=0.0)


def astar_heading_route(
    graph: nx.DiGraph,
    source,
    target,
    *,
    initial_heading_rad: float,
    heading_bins_rad: Sequence[float],
    max_heading_change_rad: float,
    turn_penalty_per_rad: float = 0.0,
    weight: str = "cost",
) -> list:
    """A* over a heading-expanded graph; returns base graph nodes."""
    expanded, start_state, sink = _build_graph_heading_expansion(
        graph, source, target, initial_heading_rad, heading_bins_rad,
        max_heading_change_rad, turn_penalty_per_rad, weight,
    )
    target_x, target_y = _node_xy(graph, target)
    cost_per_metre = _metric_cost_per_metre_lower_bound(graph, weight)

    def heuristic(state, _goal_state) -> float:
        if state == sink:
            return 0.0
        x, y = _node_xy(graph, state[0])
        return cost_per_metre * hypot(target_x - x, target_y - y)

    state_path = nx.astar_path(
        expanded, start_state, sink, heuristic=heuristic, weight="cost"
    )
    return [state[0] for state in state_path[:-1]]


def yen_k_heading_routes(
    graph: nx.DiGraph,
    source,
    target,
    *,
    initial_heading_rad: float,
    heading_bins_rad: Sequence[float],
    max_heading_change_rad: float,
    k: int = 5,
    turn_penalty_per_rad: float = 0.0,
    weight: str = "cost",
) -> list[list]:
    """Yen K shortest routes, filtering spatial loops from expanded states.

    Paths simple in the heading-expanded graph can revisit a spatial node with a
    different heading. Such paths are skipped before returning base-node routes.
    Continuous MMG maneuverability still requires a separate feasibility check.
    """
    if k < 1:
        raise ValueError("k must be >= 1")
    expanded, start_state, sink = _build_graph_heading_expansion(
        graph, source, target, initial_heading_rad, heading_bins_rad,
        max_heading_change_rad, turn_penalty_per_rad, weight,
    )
    routes: list[list] = []
    seen: set[tuple] = set()
    for state_path in nx.shortest_simple_paths(
        expanded, start_state, sink, weight="cost"
    ):
        route = [state[0] for state in state_path[:-1]]
        if len(route) != len(set(route)):
            continue
        route_key = tuple(route)
        if route_key in seen:
            continue
        seen.add(route_key)
        routes.append(route)
        if len(routes) >= k:
            break
    return routes
