from typing import Any

from pydantic import BaseModel, ConfigDict, Field


class Waypoint2D(BaseModel):
    """Local Cartesian waypoint in metres (x=east, y=north)."""

    model_config = ConfigDict(extra="forbid")

    x_m: float
    y_m: float


class ShipState(BaseModel):
    """Three-DOF ENU state: heading/yaw CCW, sway positive to port; m, m/s, rad/s."""

    model_config = ConfigDict(extra="forbid")

    x_m: float
    y_m: float
    heading_rad: float
    surge_mps: float
    sway_mps: float = 0.0
    yaw_rate_radps: float = 0.0


class TargetShipState(BaseModel):
    """Target vessel state in the same local Cartesian frame as own ship."""

    model_config = ConfigDict(extra="forbid")

    target_id: str
    x_m: float
    y_m: float
    velocity_x_mps: float
    velocity_y_mps: float
    heading_rad: float | None = None
    length_m: float | None = Field(default=None, gt=0.0)
    beam_m: float | None = Field(default=None, gt=0.0)
    covariance: list[list[float]] | None = None


class CPAResult(BaseModel):
    """Closest-point-of-approach result under constant relative velocity."""

    model_config = ConfigDict(extra="forbid")

    tcpa_s: float
    dcpa_m: float
    relative_speed_mps: float


class PathCandidate(BaseModel):
    """Candidate route in local metric coordinates."""

    model_config = ConfigDict(extra="forbid")

    candidate_id: str
    waypoints: list[Waypoint2D]
    geometric_cost: float = Field(ge=0.0)
    estimated_time_s: float | None = Field(default=None, ge=0.0)
    estimated_energy_kwh: float | None = Field(default=None, ge=0.0)
    risk_score: float | None = Field(default=None, ge=0.0)
    reference_speeds_mps: list[float] = Field(default_factory=list)
    metadata: dict[str, Any] = Field(default_factory=dict)
