from __future__ import annotations

import networkx as nx

from shipnav.global_planner import astar_route, filter_diverse_paths, yen_k_shortest_routes
from shipnav.local_planner import calculate_cpa


def main() -> None:
    graph = nx.DiGraph()
    edges = [
        ("A", "B", 1.0), ("B", "D", 1.0),
        ("A", "C", 1.2), ("C", "D", 1.0),
        ("A", "E", 1.5), ("E", "D", 1.0),
    ]
    for start, end, cost in edges:
        graph.add_edge(start, end, cost=cost)

    best = astar_route(graph, "A", "D")
    candidates = yen_k_shortest_routes(graph, "A", "D", k=3)
    diverse = filter_diverse_paths(candidates, max_overlap_ratio=0.80)

    cpa = calculate_cpa(
        own_position_m=(0.0, 0.0),
        own_velocity_mps=(5.0, 0.0),
        target_position_m=(1000.0, 100.0),
        target_velocity_mps=(0.0, 0.0),
    )

    print(f"A* best route: {best}")
    print(f"Yen candidates: {candidates}")
    print(f"Diverse candidates: {diverse}")
    print(f"CPA: TCPA={cpa.tcpa_s:.1f}s, DCPA={cpa.dcpa_m:.1f}m")


if __name__ == "__main__":
    main()
