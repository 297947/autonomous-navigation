import networkx as nx
import pytest

from shipnav.global_planner import (
    astar_route,
    build_heading_state_graph,
    euclidean_grid_heuristic,
)


def test_heading_graph_builds_path_to_virtual_goal():
    occupancy = [[False] * 5 for _ in range(5)]
    graph, start, goal = build_heading_state_graph(
        occupancy, (0, 0), (3, 2), initial_heading_rad=0.0
    )
    path = astar_route(graph, start, goal, heuristic=euclidean_grid_heuristic)
    assert path[0] == start
    assert path[-1] == goal


def test_heading_graph_rejects_blocked_start():
    occupancy = [[False] * 3 for _ in range(3)]
    occupancy[0][0] = True
    with pytest.raises(ValueError, match="start cell is blocked"):
        build_heading_state_graph(occupancy, (0, 0), (2, 2), 0.0)


def test_heading_graph_rejects_negative_risk_cost():
    occupancy = [[False] * 3 for _ in range(3)]
    with pytest.raises(ValueError, match="non-negative"):
        build_heading_state_graph(
            occupancy, (0, 0), (2, 2), 0.0, risk_cost=lambda _a, _b: -1.0
        )



def test_yen_heading_routes_respect_initial_heading_and_return_candidates():
    import math

    from shipnav.global_planner import yen_k_heading_routes

    graph = nx.DiGraph()
    graph.add_edge((0.0, 0.0), (1.0, 0.0), cost=1.0)
    graph.add_edge((1.0, 0.0), (2.0, 0.0), cost=1.0)
    graph.add_edge((1.0, 0.0), (1.0, 1.0), cost=1.2)
    graph.add_edge((1.0, 1.0), (2.0, 0.0), cost=1.2)
    paths = yen_k_heading_routes(
        graph,
        (0.0, 0.0),
        (2.0, 0.0),
        initial_heading_rad=0.0,
        heading_bins_rad=[-math.pi, -math.pi / 2, 0.0, math.pi / 2],
        max_heading_change_rad=math.pi / 2,
        k=3,
    )
    assert paths
    assert paths[0][0] == (0.0, 0.0)
    assert paths[0][-1] == (2.0, 0.0)
