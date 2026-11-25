import networkx as nx

from shipnav.global_planner import astar_route, filter_diverse_paths, yen_k_shortest_routes


def make_graph():
    graph = nx.DiGraph()
    graph.add_weighted_edges_from(
        [
            ("S", "A", 1.0), ("A", "G", 1.0),
            ("S", "B", 1.2), ("B", "G", 1.0),
            ("S", "C", 1.5), ("C", "G", 1.0),
        ],
        weight="cost",
    )
    return graph


def test_astar_finds_lowest_cost_route():
    graph = make_graph()
    assert astar_route(graph, "S", "G") == ["S", "A", "G"]


def test_yen_returns_ordered_loopless_paths():
    paths = yen_k_shortest_routes(make_graph(), "S", "G", k=3)
    assert len(paths) == 3
    assert paths[0] == ["S", "A", "G"]
    assert all(len(path) == len(set(path)) for path in paths)


def test_diversity_filter_keeps_distinct_routes():
    paths = [["S", "A", "G"], ["S", "A", "G"], ["S", "B", "G"]]
    result = filter_diverse_paths(paths, max_overlap_ratio=0.8)
    assert result == [["S", "A", "G"], ["S", "B", "G"]]
