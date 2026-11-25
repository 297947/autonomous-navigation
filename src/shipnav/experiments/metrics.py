from collections.abc import Sequence
from math import hypot


def polyline_length(points: Sequence[tuple[float, float]]) -> float:
    """Calculate 2D polyline length in metres when points are expressed in metres."""
    return sum(
        hypot(x2 - x1, y2 - y1)
        for (x1, y1), (x2, y2) in zip(points, points[1:])
    )
