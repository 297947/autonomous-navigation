"""Deterministic segment-speed planning and ETA estimation."""

from .energy_model import estimate_relative_energy_proxy
from .eta_estimator import estimate_route_eta, estimate_segment_eta
from .segmenter import RouteSegment, build_route_segments
from .speed_constraints import (
    InfeasibleSpeedProfileError,
    NodeSpeedProfile,
    SpeedConstraints,
    build_node_speed_profile,
)
from .speed_optimizer import (
    SpeedOptimizationResult,
    SpeedPlanCandidate,
    optimize_route_speed,
)

__all__ = [
    "InfeasibleSpeedProfileError",
    "NodeSpeedProfile",
    "RouteSegment",
    "SpeedConstraints",
    "SpeedOptimizationResult",
    "SpeedPlanCandidate",
    "build_node_speed_profile",
    "build_route_segments",
    "estimate_relative_energy_proxy",
    "estimate_route_eta",
    "estimate_segment_eta",
    "optimize_route_speed",
]
