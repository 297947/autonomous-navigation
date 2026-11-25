"""Shared environmental state in the project's canonical ENU frame."""
from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field, model_validator


class EnvironmentState(BaseModel):
    """Wind/current inputs in ENU global directions; SI units and radians."""

    model_config = ConfigDict(extra="forbid")

    wind_speed_mps: float | None = Field(default=None, ge=0.0)
    wind_direction_enu_rad: float | None = None
    current_speed_mps: float | None = Field(default=None, ge=0.0)
    current_direction_enu_rad: float | None = None
    water_depth_m: float | None = Field(default=None, gt=0.0)

    @model_validator(mode="after")
    def validate_direction_pairs(self):
        if self.wind_speed_mps is not None and self.wind_direction_enu_rad is None:
            raise ValueError("wind_direction_enu_rad is required when wind_speed_mps is set")
        if self.current_speed_mps is not None and self.current_direction_enu_rad is None:
            raise ValueError("current_direction_enu_rad is required when current_speed_mps is set")
        return self
