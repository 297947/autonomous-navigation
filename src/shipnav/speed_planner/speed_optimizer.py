"""Deterministic constrained speed-profile search with explicit time/energy preferences."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Sequence

from .energy_model import estimate_relative_energy_proxy
from .eta_estimator import estimate_route_eta
from .segmenter import Point2D, RouteSegment, build_route_segments
from .speed_constraints import (
    InfeasibleSpeedProfileError,
    NodeSpeedProfile,
    SpeedConstraints,
    build_node_speed_profile,
)

OBJECTIVE_WEIGHTS: dict[str, tuple[float, float]] = {
    "time": (1.0, 0.0),
    # Explicit planning preference: prioritize ETA while retaining an energy-proxy trade-off.
    "balanced": (0.7, 0.3),
    "energy": (0.0, 1.0),
}


@dataclass(frozen=True, slots=True)
class SpeedPlanCandidate:
    """One feasible speed-scale candidate considered by the deterministic optimizer."""

    objective: str
    speed_scale: float
    eta_s: float
    relative_energy_proxy_m: float
    normalized_objective: float
    node_speed_profile: NodeSpeedProfile
    segment_eta_s: tuple[float, ...]
    segment_reference_speeds_mps: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class SpeedOptimizationResult:
    """Selected speed plan and all feasible candidates for its objective."""

    segments: tuple[RouteSegment, ...]
    selected: SpeedPlanCandidate
    feasible_candidates: tuple[SpeedPlanCandidate, ...]
    rejected_speed_scales: tuple[float, ...]


def _objective_score(
    eta_s: float,
    energy_proxy_m: float,
    *,
    minimum_eta_s: float,
    minimum_energy_proxy_m: float,
    time_weight: float,
    energy_weight: float,
) -> float:
    return (
        time_weight * eta_s / minimum_eta_s
        + energy_weight * energy_proxy_m / minimum_energy_proxy_m
    )


def optimize_route_speed(
    route: Sequence[Point2D],
    *,
    objective: str = "balanced",
    constraints: SpeedConstraints | None = None,
    speed_scales: Sequence[float] = (1.0, 0.9, 0.8, 0.7),
    reference_speed_mps: float = 3.568,
    curvature_profile_per_m: Sequence[float] | None = None,
) -> SpeedOptimizationResult:
    """Search a small deterministic set of constrained speed profiles.

    The search is a transparent baseline, not a continuous global optimizer.
    Hard kinematic/turn constraints are enforced before objective ranking.
    """
    if objective not in OBJECTIVE_WEIGHTS:
        raise ValueError(f"objective must be one of {', '.join(OBJECTIVE_WEIGHTS)}")
    selected_constraints = constraints or SpeedConstraints()
    segments = build_route_segments(
        route,
        minimum_turn_length_m=selected_constraints.minimum_turn_length_m,
        curvature_profile_per_m=curvature_profile_per_m,
    )
    scales = tuple(float(value) for value in speed_scales)
    if not scales or not all(isfinite(value) and 0.0 < value <= 1.0 for value in scales):
        raise ValueError("speed_scales must be non-empty values within (0, 1]")
    if len(scales) != len(set(scales)):
        raise ValueError("speed_scales must not contain duplicates")

    time_weight, energy_weight = OBJECTIVE_WEIGHTS[objective]
    evaluated: list[tuple[float, float, float, NodeSpeedProfile, tuple[float, ...], tuple[float, ...]]] = []
    rejected: list[float] = []
    for scale in scales:
        try:
            profile = build_node_speed_profile(
                segments,
                selected_constraints,
                speed_scale=scale,
            )
        except InfeasibleSpeedProfileError:
            rejected.append(scale)
            continue
        eta_s, segment_times = estimate_route_eta(
            segments, profile.node_speeds_mps
        )
        energy_proxy = estimate_relative_energy_proxy(
            segments,
            profile.node_speeds_mps,
            reference_speed_mps=reference_speed_mps,
        )
        segment_speeds = tuple(
            0.5 * (profile.node_speeds_mps[index] + profile.node_speeds_mps[index + 1])
            for index in range(len(segments))
        )
        evaluated.append(
            (scale, eta_s, energy_proxy, profile, segment_times, segment_speeds)
        )

    if not evaluated:
        raise InfeasibleSpeedProfileError("no tested speed scale satisfies the hard constraints")
    minimum_eta = min(item[1] for item in evaluated)
    minimum_energy = min(item[2] for item in evaluated)
    candidates = tuple(
        SpeedPlanCandidate(
            objective=objective,
            speed_scale=item[0],
            eta_s=item[1],
            relative_energy_proxy_m=item[2],
            normalized_objective=_objective_score(
                item[1],
                item[2],
                minimum_eta_s=minimum_eta,
                minimum_energy_proxy_m=minimum_energy,
                time_weight=time_weight,
                energy_weight=energy_weight,
            ),
            node_speed_profile=item[3],
            segment_eta_s=item[4],
            segment_reference_speeds_mps=item[5],
        )
        for item in evaluated
    )
    selected = min(
        candidates,
        key=lambda candidate: (
            candidate.normalized_objective,
            candidate.eta_s,
            candidate.relative_energy_proxy_m,
        ),
    )
    return SpeedOptimizationResult(
        segments=segments,
        selected=selected,
        feasible_candidates=candidates,
        rejected_speed_scales=tuple(rejected),
    )
