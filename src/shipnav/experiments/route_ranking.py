"""Pareto-based route ranking from speed, robustness and chart-clearance diagnostics."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Iterable


@dataclass(frozen=True, slots=True)
class RouteCandidateMetrics:
    """Candidate metrics; all objective directions are explicit and unweighted."""

    candidate_id: int
    eta_s: float
    relative_energy_proxy_m: float
    robustness_pass_rate: float
    max_cross_track_m: float
    max_unsafe_segment_length_m: float
    graph_search_cost: float
    safe_water_clearance_m: float | None = None
    minimum_signed_buffer_clearance_m: float | None = None
    total_unsafe_segment_length_m: float = 0.0
    max_outside_excursion_depth_m: float = 0.0
    unsafe_duration_s: float = 0.0

    def __post_init__(self) -> None:
        values = (
            self.eta_s,
            self.relative_energy_proxy_m,
            self.robustness_pass_rate,
            self.max_cross_track_m,
            self.max_unsafe_segment_length_m,
            self.total_unsafe_segment_length_m,
            self.max_outside_excursion_depth_m,
            self.unsafe_duration_s,
            self.graph_search_cost,
        )
        if not all(isfinite(float(value)) for value in values):
            raise ValueError("route-ranking metrics must be finite")
        if self.eta_s <= 0 or self.relative_energy_proxy_m < 0:
            raise ValueError("ETA must be positive and energy proxy non-negative")
        if not 0.0 <= self.robustness_pass_rate <= 1.0:
            raise ValueError("robustness_pass_rate must be within [0, 1]")
        if (
            self.max_cross_track_m < 0
            or self.max_unsafe_segment_length_m < 0
            or self.total_unsafe_segment_length_m < 0
            or self.max_outside_excursion_depth_m < 0
            or self.unsafe_duration_s < 0
        ):
            raise ValueError("trajectory error metrics must be non-negative")
        if self.graph_search_cost < 0:
            raise ValueError("graph_search_cost must be non-negative")
        if self.safe_water_clearance_m is not None:
            if not isfinite(float(self.safe_water_clearance_m)) or self.safe_water_clearance_m < 0:
                raise ValueError("safe_water_clearance_m must be finite and non-negative")
            if (
                self.max_unsafe_segment_length_m > 1e-9
                or self.total_unsafe_segment_length_m > 1e-9
                or self.max_outside_excursion_depth_m > 1e-9
                or self.unsafe_duration_s > 1e-9
                or (
                    self.minimum_signed_buffer_clearance_m is not None
                    and self.minimum_signed_buffer_clearance_m < -1e-9
                )
            ):
                raise ValueError(
                    "safe-water clearance cannot be claimed after a sampled water excursion"
                )
        if self.minimum_signed_buffer_clearance_m is not None and not isfinite(
            float(self.minimum_signed_buffer_clearance_m)
        ):
            raise ValueError("minimum_signed_buffer_clearance_m must be finite when supplied")


def route_objective_vector(candidate: RouteCandidateMetrics) -> tuple[float, ...]:
    """Return a minimization vector without collapsing objectives into a weighted sum.

    Objectives: ETA, relative energy proxy, robustness failure rate, maximum
    cross-track error, worst-case and total unsafe length, maximum excursion depth,
    unsafe duration, negative valid safe-water clearance, and graph search cost.
    Clearance is zero when an unsafe segment was observed.
    """
    clearance = (
        candidate.safe_water_clearance_m
        if candidate.safe_water_clearance_m is not None
        else 0.0
    )
    return (
        candidate.eta_s,
        candidate.relative_energy_proxy_m,
        1.0 - candidate.robustness_pass_rate,
        candidate.max_cross_track_m,
        candidate.max_unsafe_segment_length_m,
        candidate.total_unsafe_segment_length_m,
        candidate.max_outside_excursion_depth_m,
        candidate.unsafe_duration_s,
        -clearance,
        candidate.graph_search_cost,
    )


def dominates(
    first: RouteCandidateMetrics,
    second: RouteCandidateMetrics,
    *,
    epsilon: float = 1e-9,
) -> bool:
    """Return True when first is no worse in every objective and strictly better in one."""
    if not isfinite(epsilon) or epsilon < 0:
        raise ValueError("epsilon must be finite and non-negative")
    first_vector = route_objective_vector(first)
    second_vector = route_objective_vector(second)
    no_worse = all(
        left <= right + epsilon
        for left, right in zip(first_vector, second_vector, strict=True)
    )
    strictly_better = any(
        left < right - epsilon
        for left, right in zip(first_vector, second_vector, strict=True)
    )
    return no_worse and strictly_better


def pareto_fronts(
    candidates: Iterable[RouteCandidateMetrics],
    *,
    epsilon: float = 1e-9,
) -> tuple[tuple[int, ...], ...]:
    """Return deterministic non-dominated fronts, starting at front 1."""
    items = tuple(candidates)
    candidate_ids = [item.candidate_id for item in items]
    if len(candidate_ids) != len(set(candidate_ids)):
        raise ValueError("candidate_id values must be unique")
    if not items:
        return tuple()

    remaining = {item.candidate_id: item for item in items}
    fronts: list[tuple[int, ...]] = []
    while remaining:
        current = [
            candidate_id
            for candidate_id, candidate in remaining.items()
            if not any(
                dominates(other, candidate, epsilon=epsilon)
                for other_id, other in remaining.items()
                if other_id != candidate_id
            )
        ]
        if not current:
            raise RuntimeError("Pareto sorting failed to identify a non-dominated front")
        current.sort()
        fronts.append(tuple(current))
        for candidate_id in current:
            del remaining[candidate_id]
    return tuple(fronts)


def rank_route_candidates(
    candidates: Iterable[RouteCandidateMetrics],
    *,
    cross_track_limit_m: float = 75.0,
    epsilon: float = 1e-9,
) -> tuple[dict[str, int | float | bool | str | None], ...]:
    """Create Pareto fronts and an explicit lexicographic presentation order.

    The presentation order is not a scalar optimization score: front first,
    then higher robustness pass rate, lower total unsafe length, lower maximum
    excursion depth, shorter unsafe duration, lower worst-condition unsafe length,
    larger valid clearance, lower ETA, lower energy proxy, lower graph cost and ID.
    """
    limit = float(cross_track_limit_m)
    if not isfinite(limit) or limit <= 0:
        raise ValueError("cross_track_limit_m must be finite and positive")
    items = tuple(candidates)
    fronts = pareto_fronts(items, epsilon=epsilon)
    front_by_id = {
        candidate_id: front_index
        for front_index, front in enumerate(fronts, start=1)
        for candidate_id in front
    }
    output = []
    for candidate in items:
        dominated_by = sum(
            dominates(other, candidate, epsilon=epsilon)
            for other in items
            if other.candidate_id != candidate.candidate_id
        )
        dominates_count = sum(
            dominates(candidate, other, epsilon=epsilon)
            for other in items
            if other.candidate_id != candidate.candidate_id
        )
        water_excursion = (
            candidate.max_unsafe_segment_length_m > epsilon
            or candidate.total_unsafe_segment_length_m > epsilon
            or candidate.max_outside_excursion_depth_m > epsilon
            or candidate.unsafe_duration_s > epsilon
            or (
                candidate.minimum_signed_buffer_clearance_m is not None
                and candidate.minimum_signed_buffer_clearance_m < -epsilon
            )
        )
        clearance = (
            candidate.safe_water_clearance_m
            if not water_excursion
            else None
        )
        hard_gate_failure_reasons: list[str] = []
        if candidate.robustness_pass_rate < 1.0 - epsilon:
            hard_gate_failure_reasons.append("not_all_recorded_conditions_feasible")
        if candidate.max_cross_track_m > limit + epsilon:
            hard_gate_failure_reasons.append("cross_track_limit_exceeded")
        if water_excursion:
            hard_gate_failure_reasons.append("buffered_safe_water_excursion")
        output.append(
            {
                "candidate_id": candidate.candidate_id,
                "pareto_front": front_by_id[candidate.candidate_id],
                "is_pareto_optimal": front_by_id[candidate.candidate_id] == 1,
                "dominates_count": dominates_count,
                "dominated_by_count": dominated_by,
                "eta_s": candidate.eta_s,
                "relative_energy_proxy_m": candidate.relative_energy_proxy_m,
                "robustness_pass_rate": candidate.robustness_pass_rate,
                "max_cross_track_m": candidate.max_cross_track_m,
                "cross_track_limit_exceeded": candidate.max_cross_track_m > limit + epsilon,
                "max_unsafe_segment_length_m": candidate.max_unsafe_segment_length_m,
                "total_unsafe_segment_length_m": candidate.total_unsafe_segment_length_m,
                "max_outside_excursion_depth_m": candidate.max_outside_excursion_depth_m,
                "unsafe_duration_s": candidate.unsafe_duration_s,
                "minimum_signed_buffer_clearance_m": candidate.minimum_signed_buffer_clearance_m,
                "water_excursion_observed": water_excursion,
                "safe_water_clearance_m": clearance,
                "graph_search_cost": candidate.graph_search_cost,
                "has_robustness_failures": candidate.robustness_pass_rate < 1.0 - epsilon,
                "hard_gate_accepted": not hard_gate_failure_reasons,
                "hard_gate_failure_reasons": ";".join(hard_gate_failure_reasons),
            }
        )

    output.sort(
        key=lambda row: (
            int(row["pareto_front"]),
            -float(row["robustness_pass_rate"]),
            float(row["total_unsafe_segment_length_m"]),
            float(row["max_outside_excursion_depth_m"]),
            float(row["unsafe_duration_s"]),
            float(row["max_unsafe_segment_length_m"]),
            -float(row["safe_water_clearance_m"] or 0.0),
            float(row["eta_s"]),
            float(row["relative_energy_proxy_m"]),
            float(row["graph_search_cost"]),
            int(row["candidate_id"]),
        )
    )
    for priority, row in enumerate(output, start=1):
        row["priority_order"] = priority
    return tuple(output)
