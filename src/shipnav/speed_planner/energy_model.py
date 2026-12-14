"""Relative propulsion-energy proxy without claiming physical fuel or kWh."""

from __future__ import annotations

from math import isfinite
from typing import Sequence

from .segmenter import RouteSegment


def estimate_relative_energy_proxy(
    segments: Sequence[RouteSegment],
    node_speeds_mps: Sequence[float],
    *,
    reference_speed_mps: float = 3.568,
) -> float:
    """Return an equivalent-distance proxy proportional to integral(v^2 ds).

    Under a constant resistance/propulsive-efficiency coefficient, propulsion
    power is approximated as proportional to v^3 and energy as integral(v^2 ds).
    Dividing by reference_speed^2 leaves metres. This is a relative proxy only;
    it is not physical shaft energy, fuel consumption or kWh.
    """
    reference_speed = float(reference_speed_mps)
    if not isfinite(reference_speed) or reference_speed <= 0:
        raise ValueError("reference_speed_mps must be finite and positive")
    if len(node_speeds_mps) != len(segments) + 1:
        raise ValueError("node_speeds_mps must have one more entry than segments")
    proxy = 0.0
    for index, segment in enumerate(segments):
        start_speed = float(node_speeds_mps[index])
        end_speed = float(node_speeds_mps[index + 1])
        if not isfinite(start_speed) or not isfinite(end_speed) or min(start_speed, end_speed) < 0:
            raise ValueError("node speeds must be finite and non-negative")
        # For constant acceleration, the distance-average of v^2 is
        # (v_start^2 + v_end^2) / 2, not the square of mean speed.
        mean_squared_speed = 0.5 * (start_speed**2 + end_speed**2)
        proxy += segment.length_m * mean_squared_speed / reference_speed**2
    return proxy
