from datetime import datetime
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field


class GeoPoint(BaseModel):
    """Geographic coordinate in WGS84; convert to local metric coordinates before planning."""

    model_config = ConfigDict(extra="forbid")

    latitude_deg: float = Field(ge=-90.0, le=90.0)
    longitude_deg: float = Field(ge=-180.0, le=180.0)
    name: str | None = None


class TaskConfig(BaseModel):
    """Validated, structured representation of an operator's navigation task."""

    model_config = ConfigDict(extra="forbid")

    task_id: str
    version: int = Field(default=1, ge=1)
    description: str = ""
    start: GeoPoint | None = None
    goal: GeoPoint
    required_waypoints: list[GeoPoint] = Field(default_factory=list)
    arrival_deadline: datetime | None = None
    hard_constraints: dict[str, Any] = Field(default_factory=dict)
    optimization_objectives: list[str] = Field(default_factory=list)
    preference: Literal["safety", "economy", "time", "balanced"] = "balanced"
