from collections.abc import Hashable, Sequence
from math import hypot

import networkx as nx

from shipnav.global_planner.diversity import filter_diverse_paths
from shipnav.global_planner.graph_search import astar_route, yen_k_shortest_routes
from shipnav.global_planner.heading_graph import astar_heading_route, yen_k_heading_routes
from shipnav.schemas.coordination import WorkflowState
from shipnav.schemas.navigation import PathCandidate, Waypoint2D


def _node_xy(graph: nx.DiGraph, node: Hashable) -> tuple[float, float]:
    attrs = graph.nodes[node]
    if "x_m" in attrs and "y_m" in attrs:
        return float(attrs["x_m"]), float(attrs["y_m"])
    if "x" in attrs and "y" in attrs:
        return float(attrs["x"]), float(attrs["y"])
    if "pos" in attrs and len(attrs["pos"]) == 2:
        return float(attrs["pos"][0]), float(attrs["pos"][1])
    if isinstance(node, tuple) and len(node) == 2:
        return float(node[0]), float(node[1])
    raise ValueError(f"Graph node {node!r} has no x/y coordinates")


class GlobalPlanningAgent:
    """NetworkX global planner with optional discrete heading constraints."""

    def __init__(
        self, graph: nx.DiGraph | None = None, candidate_count: int = 5,
        heading_bins_rad: Sequence[float] | None = None,
        max_heading_change_rad: float | None = None,
        initial_heading_rad: float | None = None,
        turn_penalty_per_rad: float = 0.0,
        max_edge_overlap_ratio: float = 0.80,
    ):
        if candidate_count < 1:
            raise ValueError("candidate_count must be >= 1")
        self.graph = graph
        self.candidate_count = candidate_count
        self.heading_bins_rad = list(heading_bins_rad) if heading_bins_rad is not None else None
        self.max_heading_change_rad = max_heading_change_rad
        self.initial_heading_rad = initial_heading_rad
        self.turn_penalty_per_rad = turn_penalty_per_rad
        self.max_edge_overlap_ratio = max_edge_overlap_ratio
        if self.heading_bins_rad is not None and (
            max_heading_change_rad is None or initial_heading_rad is None
        ):
            raise ValueError("Heading-constrained mode requires heading limit and initial heading.")

    def _to_candidate(self, path: list, index: int, heading_mode: bool) -> PathCandidate:
        coords = [_node_xy(self.graph, node) for node in path]
        waypoints = [Waypoint2D(x_m=x, y_m=y) for x, y in coords]
        length = sum(
            hypot(x2 - x1, y2 - y1)
            for (x1, y1), (x2, y2) in zip(coords, coords[1:])
        )
        return PathCandidate(
            candidate_id=f"global_candidate_{index}",
            waypoints=waypoints,
            geometric_cost=length,
            metadata={"geometric_length_m": length, "node_path": [repr(n) for n in path],
                      "heading_constrained": heading_mode},
        )

    def __call__(self, state: WorkflowState) -> WorkflowState:
        if self.graph is None:
            return {"errors": ["Global planner has no navigation graph configured."]}
        source, target = state.get("start_node"), state.get("goal_node")
        if source is None or target is None:
            return {"errors": ["Global planner requires start_node and goal_node."]}
        heading_mode = self.heading_bins_rad is not None
        try:
            if heading_mode:
                best = astar_heading_route(
                    self.graph, source, target,
                    initial_heading_rad=float(self.initial_heading_rad),
                    heading_bins_rad=self.heading_bins_rad,
                    max_heading_change_rad=float(self.max_heading_change_rad),
                    turn_penalty_per_rad=self.turn_penalty_per_rad,
                )
                paths = yen_k_heading_routes(
                    self.graph, source, target,
                    initial_heading_rad=float(self.initial_heading_rad),
                    heading_bins_rad=self.heading_bins_rad,
                    max_heading_change_rad=float(self.max_heading_change_rad),
                    k=self.candidate_count,
                    turn_penalty_per_rad=self.turn_penalty_per_rad,
                )
            else:
                best = astar_route(self.graph, source, target, weight="cost")
                paths = yen_k_shortest_routes(
                    self.graph, source, target, k=self.candidate_count, weight="cost"
                )
            if best not in paths:
                paths.insert(0, best)
            paths = filter_diverse_paths(
                paths[:self.candidate_count],
                max_overlap_ratio=self.max_edge_overlap_ratio,
            )
            candidates = [
                self._to_candidate(path, idx + 1, heading_mode)
                for idx, path in enumerate(paths)
            ]
        except (nx.NetworkXNoPath, nx.NodeNotFound, ValueError, KeyError) as exc:
            return {"errors": [f"Global route search failed: {type(exc).__name__}: {exc}"]}
        if not candidates:
            return {"errors": ["No candidate route remains after diversity filtering."]}
        return {
            "candidate_node_paths": paths,
            "candidate_routes": candidates,
            "selected_node_path": paths[0],
            "selected_route": candidates[0],
            "local_iteration": 0,
            "errors": [],
        }
