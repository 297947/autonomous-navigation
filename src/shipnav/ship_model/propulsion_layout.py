"""Architecture-neutral force aggregation for MMG propulsion/rudder layouts.

Body-axis convention in this module:
- x: forward
- y: port
- N: positive yaw to port (counter-clockwise viewed from above)

This module aggregates already-computed component forces. It does not estimate
propeller thrust, rudder inflow or hull/appendage interaction coefficients.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class PropellerStation:
    """A propeller's location and diameter in the body-fixed frame."""

    station_id: str
    x_over_lpp: float
    y_over_lpp: float
    diameter_m: float


@dataclass(frozen=True)
class RudderStation:
    """A rudder's location and geometric/actuator envelope."""

    station_id: str
    x_over_lpp: float
    y_over_lpp: float
    area_m2: float
    max_angle_deg: float
    max_rate_deg_s: float


@dataclass(frozen=True)
class PropulsionSteeringLayout:
    """A candidate propulsion/steering architecture; not a vessel identification."""

    architecture_id: str
    propellers: tuple[PropellerStation, ...]
    rudders: tuple[RudderStation, ...]

    def validate(self) -> None:
        if not self.architecture_id.strip():
            raise ValueError("architecture_id must be non-empty")
        if not self.propellers:
            raise ValueError("at least one propeller station is required")
        if not self.rudders:
            raise ValueError("at least one rudder station is required")

        propeller_ids = [item.station_id for item in self.propellers]
        rudder_ids = [item.station_id for item in self.rudders]
        if any(not value.strip() for value in propeller_ids + rudder_ids):
            raise ValueError("all actuator station ids must be non-empty")
        if len(set(propeller_ids)) != len(propeller_ids):
            raise ValueError("propeller station ids must be unique")
        if len(set(rudder_ids)) != len(rudder_ids):
            raise ValueError("rudder station ids must be unique")

        for item in self.propellers:
            _finite(item.x_over_lpp, f"{item.station_id}.x_over_lpp")
            _finite(item.y_over_lpp, f"{item.station_id}.y_over_lpp")
            _positive(item.diameter_m, f"{item.station_id}.diameter_m")
        for item in self.rudders:
            _finite(item.x_over_lpp, f"{item.station_id}.x_over_lpp")
            _finite(item.y_over_lpp, f"{item.station_id}.y_over_lpp")
            _positive(item.area_m2, f"{item.station_id}.area_m2")
            _positive(item.max_angle_deg, f"{item.station_id}.max_angle_deg")
            _positive(item.max_rate_deg_s, f"{item.station_id}.max_rate_deg_s")

    @property
    def propeller_count(self) -> int:
        return len(self.propellers)

    @property
    def rudder_count(self) -> int:
        return len(self.rudders)


@dataclass(frozen=True)
class BodyForceComponent:
    """A component force applied at a normalized body-axis location."""

    component_id: str
    x_over_lpp: float
    y_over_lpp: float
    force_x_n: float
    force_y_n: float


@dataclass(frozen=True)
class BodyWrench:
    """Resultant body-axis forces and yaw moment."""

    force_x_n: float
    force_y_n: float
    yaw_moment_nm: float


def _finite(value: float, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{label} must be finite")
    return result


def _positive(value: float, label: str) -> float:
    result = _finite(value, label)
    if result <= 0.0:
        raise ValueError(f"{label} must be positive")
    return result


def aggregate_body_forces(
    components: tuple[BodyForceComponent, ...] | list[BodyForceComponent],
    lpp_m: float,
) -> BodyWrench:
    """Sum component forces and their yaw moments in the declared ENU body axes.

    For each component, N = x * Fy - y * Fx. Coordinates are normalized by Lpp.
    A forward force on a starboard-offset (negative port-y) propeller therefore
    creates a positive port-yaw moment, as expected for differential thrust.
    """
    length = _positive(lpp_m, "lpp_m")
    force_x = 0.0
    force_y = 0.0
    yaw_moment = 0.0

    for item in components:
        x = _finite(item.x_over_lpp, f"{item.component_id}.x_over_lpp") * length
        y = _finite(item.y_over_lpp, f"{item.component_id}.y_over_lpp") * length
        fx = _finite(item.force_x_n, f"{item.component_id}.force_x_n")
        fy = _finite(item.force_y_n, f"{item.component_id}.force_y_n")
        force_x += fx
        force_y += fy
        yaw_moment += x * fy - y * fx

    return BodyWrench(
        force_x_n=force_x,
        force_y_n=force_y,
        yaw_moment_nm=yaw_moment,
    )
