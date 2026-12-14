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



def test_metric_heading_astar_matches_yen_and_yen_filters_spatial_loops():
    import math

    from shipnav.global_planner import astar_heading_route, yen_k_heading_routes

    graph = nx.DiGraph()
    graph.add_edge((0.0, 0.0), (1.0, 0.0), cost=1.0)
    graph.add_edge((1.0, 0.0), (2.0, 0.0), cost=1.0)
    graph.add_edge((0.0, 0.0), (1.0, 1.0), cost=1.5)
    graph.add_edge((1.0, 1.0), (2.0, 0.0), cost=1.5)
    graph.add_edge((1.0, 0.0), (1.0, 1.0), cost=0.1)
    graph.add_edge((1.0, 1.0), (1.0, 0.0), cost=0.1)

    kwargs = {
        "initial_heading_rad": 0.0,
        "heading_bins_rad": [index * math.pi / 4 for index in range(8)],
        "max_heading_change_rad": math.pi,
        "turn_penalty_per_rad": 0.0,
    }
    astar_path = astar_heading_route(
        graph, (0.0, 0.0), (2.0, 0.0), **kwargs
    )
    yen_paths = yen_k_heading_routes(
        graph, (0.0, 0.0), (2.0, 0.0), k=10, **kwargs
    )

    assert yen_paths
    assert all(len(path) == len(set(path)) for path in yen_paths)
    astar_cost = sum(
        graph.edges[u, v]["cost"]
        for u, v in zip(astar_path, astar_path[1:])
    )
    yen_cost = sum(
        graph.edges[u, v]["cost"]
        for u, v in zip(yen_paths[0], yen_paths[0][1:])
    )
    assert astar_cost == pytest.approx(yen_cost)
