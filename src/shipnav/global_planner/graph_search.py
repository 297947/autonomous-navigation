from collections.abc import Callable, Hashable
from itertools import islice

import networkx as nx

Node = Hashable
Heuristic = Callable[[Node, Node], float]


def astar_route(
    graph: nx.DiGraph,
    source: Node,
    target: Node,
    heuristic: Heuristic | None = None,
    weight: str = "cost",
) -> list[Node]:
    """Run NetworkX A*. For heading-aware grids, use heading_graph's heuristic."""
    if not isinstance(graph, nx.DiGraph):
        raise TypeError("graph must be a networkx.DiGraph")
    if heuristic is None:
        heuristic = lambda _node, _goal: 0.0
    return nx.astar_path(graph, source, target, heuristic=heuristic, weight=weight)


def yen_k_shortest_routes(
    graph: nx.DiGraph,
    source: Node,
    target: Node,
    k: int = 5,
    weight: str = "cost",
) -> list[list[Node]]:
    """Return up to k loopless routes using NetworkX's Yen-based implementation."""
    if k < 1:
        raise ValueError("k must be >= 1")
    if not isinstance(graph, nx.DiGraph):
        raise TypeError("graph must be a networkx.DiGraph")
    return list(islice(nx.shortest_simple_paths(graph, source, target, weight=weight), k))
