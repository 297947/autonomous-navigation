import networkx as nx
import pytest

from shipnav.global_planner.grid_graph import (
    grid_cell_to_world,
    occupancy_grid_to_digraph,
    world_to_grid_cell,
)


def test_occupancy_grid_builds_metric_graph_and_avoids_obstacle():
    occupancy = [
        [False, False, False],
        [False, True, False],
        [False, False, False],
    ]
    graph = occupancy_grid_to_digraph(
        occupancy, 10.0, origin_x_m=100.0, origin_y_m=200.0, connectivity=4
    )
    assert graph.number_of_nodes() == 8
    assert graph.nodes[(0, 0)]["x_m"] == pytest.approx(105.0)
    path = nx.shortest_path(graph, (0, 1), (2, 1), weight="cost")
    assert (1, 1) not in path
    assert graph.edges[(0, 1), (0, 0)]["distance_m"] == pytest.approx(10.0)


def test_diagonal_corner_cutting_is_blocked_by_default():
    occupancy = [[False, True], [True, False]]
    graph = occupancy_grid_to_digraph(occupancy, 5.0, connectivity=8)
    assert not graph.has_edge((0, 0), (1, 1))


def test_diagonal_corner_cutting_can_be_explicitly_enabled():
    occupancy = [[False, True], [True, False]]
    graph = occupancy_grid_to_digraph(
        occupancy, 5.0, connectivity=8, allow_diagonal_corner_cutting=True
    )
    assert graph.has_edge((0, 0), (1, 1))
    assert graph.edges[(0, 0), (1, 1)]["distance_m"] == pytest.approx(5.0 * 2**0.5)


def test_grid_coordinate_conversion_uses_cell_centres():
    assert grid_cell_to_world((2, 3), 4.0, 10.0, 20.0) == pytest.approx((20.0, 34.0))
    assert world_to_grid_cell(20.0, 34.0, 4.0, 10.0, 20.0) == (2, 3)


def test_negative_risk_penalty_is_rejected():
    with pytest.raises(ValueError, match="non-negative"):
        occupancy_grid_to_digraph(
            [[False, False]], 1.0, connectivity=4,
            risk_cost=lambda _a, _b: -1.0,
        )
