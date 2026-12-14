"""Hard speed, acceleration, deceleration and turn-rate constraint propagation."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite, sqrt
from typing import Sequence

from .segmenter import RouteSegment


class InfeasibleSpeedProfileError(ValueError):
    """Raised when route geometry and kinematic limits admit no speed profile."""


@dataclass(frozen=True, slots=True)
class SpeedConstraints:
    """Explicit planning assumptions; values require target-vessel calibration."""

    min_speed_mps: float = 1.0
    max_speed_mps: float = 5.5
    start_speed_mps: float = 3.568
    terminal_speed_mps: float = 0.0
    max_accel_mps2: float = 0.05
    max_decel_mps2: float = 0.10
    max_lateral_accel_mps2: float = 0.25
    max_yaw_rate_radps: float = 0.05
    minimum_turn_length_m: float = 25.0

    def __post_init__(self) -> None:
        values = (
            self.min_speed_mps,
            self.max_speed_mps,
            self.start_speed_mps,
            self.terminal_speed_mps,
            self.max_accel_mps2,
            self.max_decel_mps2,
            self.max_lateral_accel_mps2,
            self.max_yaw_rate_radps,
            self.minimum_turn_length_m,
        )
        if not all(isfinite(float(value)) for value in values):
            raise ValueError("speed constraint values must be finite")
        if self.min_speed_mps <= 0 or self.max_speed_mps <= self.min_speed_mps:
            raise ValueError("speed bounds must satisfy 0 < min_speed < max_speed")
        if not 0 <= self.terminal_speed_mps <= self.max_speed_mps:
            raise ValueError("terminal_speed_mps must be within [0, max_speed_mps]")
        if not self.min_speed_mps <= self.start_speed_mps <= self.max_speed_mps:
            raise ValueError("start_speed_mps must lie within the configured speed bounds")
        if min(
            self.max_accel_mps2,
            self.max_decel_mps2,
            self.max_lateral_accel_mps2,
            self.max_yaw_rate_radps,
            self.minimum_turn_length_m,
        ) <= 0:
            raise ValueError("acceleration, turn-rate and turn-length limits must be positive")


@dataclass(frozen=True, slots=True)
class NodeSpeedProfile:
    """Speed solution at route vertices and its active geometric limits."""

    node_speeds_mps: tuple[float, ...]
    node_speed_caps_mps: tuple[float, ...]
    node_curvature_proxy_per_m: tuple[float, ...]
    max_lateral_accel_proxy_mps2: float
    max_yaw_rate_proxy_radps: float
    speed_scale: float


def _reachable_speed(speed_mps: float, acceleration_mps2: float, distance_m: float) -> float:
    return sqrt(max(0.0, speed_mps * speed_mps + 2.0 * acceleration_mps2 * distance_m))


def build_node_speed_profile(
    segments: Sequence[RouteSegment],
    constraints: SpeedConstraints,
    *,
    speed_scale: float = 1.0,
) -> NodeSpeedProfile:
    """Apply curvature speed caps followed by forward/backward kinematic passes."""
    if not segments:
        raise ValueError("at least one route segment is required")
    scale = float(speed_scale)
    if not isfinite(scale) or not 0.0 < scale <= 1.0:
        raise ValueError("speed_scale must be finite and within (0, 1]")

    node_count = len(segments) + 1
    curvatures = [0.0] * node_count
    for segment in segments:
        if not isfinite(segment.length_m) or segment.length_m <= 0:
            raise ValueError("segment lengths must be finite and positive")
        curvatures[segment.index] = max(
            curvatures[segment.index], segment.curvature_start_per_m
        )
        curvatures[segment.index + 1] = max(
            curvatures[segment.index + 1], segment.curvature_end_per_m
        )

    caps = [constraints.max_speed_mps] * node_count
    for index, curvature in enumerate(curvatures):
        if curvature > 1e-12:
            lateral_cap = sqrt(constraints.max_lateral_accel_mps2 / curvature)
            yaw_cap = constraints.max_yaw_rate_radps / curvature
            caps[index] = min(caps[index], lateral_cap, yaw_cap)
        if index not in (0, node_count - 1):
            caps[index] = max(constraints.min_speed_mps, caps[index] * scale)

    if constraints.start_speed_mps > caps[0] + 1e-9:
        raise InfeasibleSpeedProfileError("initial speed exceeds the first-node speed cap")
    if constraints.terminal_speed_mps > caps[-1] + 1e-9:
        raise InfeasibleSpeedProfileError("terminal speed exceeds the final-node speed cap")

    speeds = list(caps)
    speeds[0] = constraints.start_speed_mps
    speeds[-1] = constraints.terminal_speed_mps

    # Forward pass: acceleration-limited reachability.
    for index, segment in enumerate(segments):
        reachable = _reachable_speed(
            speeds[index], constraints.max_accel_mps2, segment.length_m
        )
        if index + 1 == node_count - 1:
            if speeds[index + 1] > reachable + 1e-9:
                raise InfeasibleSpeedProfileError(
                    f"terminal speed is unreachable on segment {index}"
                )
        else:
            speeds[index + 1] = min(speeds[index + 1], reachable, caps[index + 1])

    # Backward pass: deceleration-limited reachability.
    for index in range(len(segments) - 1, -1, -1):
        reachable = _reachable_speed(
            speeds[index + 1], constraints.max_decel_mps2, segments[index].length_m
        )
        if index == 0:
            if speeds[index] > reachable + 1e-9:
                raise InfeasibleSpeedProfileError(
                    "initial speed cannot decelerate to the first constrained waypoint"
                )
        else:
            speeds[index] = min(speeds[index], reachable, caps[index])

    for index, speed in enumerate(speeds):
        if index not in (0, node_count - 1) and speed < constraints.min_speed_mps - 1e-9:
            raise InfeasibleSpeedProfileError(
                f"node {index} speed {speed:.3f} m/s is below minimum speed"
            )

    lateral_values = [
        speed * speed * curvature
        for speed, curvature in zip(speeds, curvatures, strict=True)
    ]
    yaw_values = [
        speed * curvature
        for speed, curvature in zip(speeds, curvatures, strict=True)
    ]
    max_lateral = max(lateral_values, default=0.0)
    max_yaw = max(yaw_values, default=0.0)
    if max_lateral > constraints.max_lateral_accel_mps2 + 1e-8:
        raise InfeasibleSpeedProfileError("lateral acceleration proxy exceeds configured limit")
    if max_yaw > constraints.max_yaw_rate_radps + 1e-8:
        raise InfeasibleSpeedProfileError("yaw-rate proxy exceeds configured limit")

    return NodeSpeedProfile(
        node_speeds_mps=tuple(speeds),
        node_speed_caps_mps=tuple(caps),
        node_curvature_proxy_per_m=tuple(curvatures),
        max_lateral_accel_proxy_mps2=max_lateral,
        max_yaw_rate_proxy_radps=max_yaw,
        speed_scale=scale,
    )
