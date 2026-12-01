"""Deterministic one-factor-at-a-time route-following robustness scenarios."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from math import isfinite
from typing import Iterable

CONTROLLER_PROFILES: dict[str, tuple[float, float]] = {
    "baseline": (0.8, 1.5),
    "low_heading_gain": (0.6, 1.5),
    "high_heading_gain": (1.0, 1.5),
    "high_yaw_damping": (0.8, 2.0),
    "heading_kp_065": (0.65, 1.5),
    "heading_kp_070": (0.70, 1.5),
    "heading_kp_075": (0.75, 1.5),
    "heading_kp_068": (0.68, 1.5),
    "heading_kp_069": (0.69, 1.5),
    "heading_kp_078": (0.78, 1.5),
    "heading_kp_079": (0.79, 1.5),
}


@dataclass(frozen=True, slots=True)
class RouteRobustnessScenario:
    """One deterministic operating point in a route-following sensitivity campaign."""

    scenario_id: str
    scenario_type: str
    speed_mps: float
    initial_heading_offset_deg: float
    heading_kp: float
    yaw_rate_kd: float

    def __post_init__(self) -> None:
        if not self.scenario_id or not self.scenario_id.replace("_", "").isalnum():
            raise ValueError("scenario_id must be a non-empty alphanumeric/underscore identifier")
        if self.scenario_type not in {"nominal", "speed", "heading", "controller"}:
            raise ValueError("unsupported route robustness scenario_type")
        numeric = (
            self.speed_mps,
            self.initial_heading_offset_deg,
            self.heading_kp,
            self.yaw_rate_kd,
        )
        if not all(isfinite(float(value)) for value in numeric):
            raise ValueError("scenario parameters must be finite")
        if self.speed_mps <= 0:
            raise ValueError("scenario speed_mps must be positive")
        if self.heading_kp < 0 or self.yaw_rate_kd < 0:
            raise ValueError("controller gains must be non-negative")

    def to_dict(self) -> dict[str, str | float]:
        return asdict(self)


def _float_slug(value: float) -> str:
    text = f"{value:.6g}".replace("-", "m").replace(".", "p")
    return text


def build_route_robustness_scenarios(
    *,
    base_speed_mps: float,
    speed_values_mps: Iterable[float],
    heading_offsets_deg: Iterable[float],
    controller_profile_names: Iterable[str],
) -> tuple[RouteRobustnessScenario, ...]:
    """Build a deduplicated one-factor-at-a-time matrix around a nominal condition.

    The nominal point is always included exactly once. Speed, heading and controller
    variations are then added independently, avoiding an uncontrolled Cartesian product.
    """
    base_speed = float(base_speed_mps)
    if not isfinite(base_speed) or base_speed <= 0:
        raise ValueError("base_speed_mps must be finite and positive")

    scenarios: list[RouteRobustnessScenario] = [
        RouteRobustnessScenario(
            scenario_id="nominal",
            scenario_type="nominal",
            speed_mps=base_speed,
            initial_heading_offset_deg=0.0,
            heading_kp=CONTROLLER_PROFILES["baseline"][0],
            yaw_rate_kd=CONTROLLER_PROFILES["baseline"][1],
        )
    ]
    seen: set[tuple[float, float, float, float]] = {
        (round(base_speed, 9), 0.0, 0.8, 1.5)
    }

    for raw_speed in speed_values_mps:
        speed = float(raw_speed)
        if not isfinite(speed) or speed <= 0:
            raise ValueError("all speed sweep values must be finite and positive")
        key = (round(speed, 9), 0.0, 0.8, 1.5)
        if key in seen:
            continue
        seen.add(key)
        scenarios.append(
            RouteRobustnessScenario(
                scenario_id=f"speed_{_float_slug(speed)}",
                scenario_type="speed",
                speed_mps=speed,
                initial_heading_offset_deg=0.0,
                heading_kp=0.8,
                yaw_rate_kd=1.5,
            )
        )

    for raw_offset in heading_offsets_deg:
        offset = float(raw_offset)
        if not isfinite(offset) or not -180.0 <= offset <= 180.0:
            raise ValueError("heading offsets must be finite and within [-180, 180] degrees")
        key = (round(base_speed, 9), round(offset, 9), 0.8, 1.5)
        if key in seen:
            continue
        seen.add(key)
        sign = "p" if offset > 0 else "m"
        scenarios.append(
            RouteRobustnessScenario(
                scenario_id=f"heading_{sign}{_float_slug(abs(offset))}",
                scenario_type="heading",
                speed_mps=base_speed,
                initial_heading_offset_deg=offset,
                heading_kp=0.8,
                yaw_rate_kd=1.5,
            )
        )

    for profile_name in controller_profile_names:
        name = str(profile_name).strip()
        if name not in CONTROLLER_PROFILES:
            raise ValueError(
                f"unknown controller profile {name!r}; "
                f"choose from {', '.join(CONTROLLER_PROFILES)}"
            )
        heading_kp, yaw_rate_kd = CONTROLLER_PROFILES[name]
        key = (round(base_speed, 9), 0.0, heading_kp, yaw_rate_kd)
        if key in seen:
            continue
        seen.add(key)
        scenarios.append(
            RouteRobustnessScenario(
                scenario_id=f"controller_{name}",
                scenario_type="controller",
                speed_mps=base_speed,
                initial_heading_offset_deg=0.0,
                heading_kp=heading_kp,
                yaw_rate_kd=yaw_rate_kd,
            )
        )

    identifiers = [scenario.scenario_id for scenario in scenarios]
    if len(identifiers) != len(set(identifiers)):
        raise ValueError("scenario identifiers are not unique")
    return tuple(scenarios)
