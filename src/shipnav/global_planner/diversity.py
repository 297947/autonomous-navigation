from collections.abc import Hashable, Iterable, Sequence


def edge_overlap_ratio(path_a: Sequence[Hashable], path_b: Sequence[Hashable]) -> float:
    """Shared directed-edge fraction relative to the shorter path."""
    edges_a = set(zip(path_a, path_a[1:]))
    edges_b = set(zip(path_b, path_b[1:]))
    if not edges_a or not edges_b:
        return 1.0 if edges_a == edges_b else 0.0
    return len(edges_a & edges_b) / min(len(edges_a), len(edges_b))


def filter_diverse_paths(
    paths: Iterable[Sequence[Hashable]],
    max_overlap_ratio: float = 0.80,
) -> list[list[Hashable]]:
    """Greedily keep paths whose overlap with every retained path is within threshold."""
    if not 0.0 <= max_overlap_ratio <= 1.0:
        raise ValueError("max_overlap_ratio must be between 0 and 1")
    retained: list[list[Hashable]] = []
    for path in paths:
        candidate = list(path)
        if all(
            edge_overlap_ratio(candidate, existing) <= max_overlap_ratio
            for existing in retained
        ):
            retained.append(candidate)
    return retained
