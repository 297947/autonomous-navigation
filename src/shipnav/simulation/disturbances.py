"""Coordinate-safe adapters for COLAV Simulator environmental disturbances."""
from __future__ import annotations

from typing import Any

from shipnav.schemas.environment import EnvironmentState
from shipnav.ship_model.frames import ne_heading_to_enu
from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringEnvironment


def _disturbance_dict(w: Any, name: str) -> dict:
    if w is None:
        return {}
    value = getattr(w, name, {})
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise TypeError(f"COLAV disturbance field {name!r} must be a dictionary")
    return value


def colav_disturbance_to_environment_state(w: Any) -> EnvironmentState | None:
    """Convert COLAV's NE global wind/current directions to project ENU directions."""
    if w is None:
        return None
    wind = _disturbance_dict(w, "wind")
    currents = _disturbance_dict(w, "currents")
    return EnvironmentState(
        wind_speed_mps=wind.get("speed"),
        wind_direction_enu_rad=(
            ne_heading_to_enu(float(wind["direction"])) if "direction" in wind else None
        ),
        current_speed_mps=currents.get("speed"),
        current_direction_enu_rad=(
            ne_heading_to_enu(float(currents["direction"])) if "direction" in currents else None
        ),
    )


def colav_disturbance_to_pymaneuvering(
    w: Any,
    *,
    water_depth_m: float | None = None,
) -> PymaneuveringEnvironment | None:
    """Convert COLAV DisturbanceData to pymaneuvering's global NE environment API."""
    if w is None:
        return None
    wind = _disturbance_dict(w, "wind")
    currents = _disturbance_dict(w, "currents")
    return PymaneuveringEnvironment(
        water_depth_m=water_depth_m,
        fl_vel_mps=currents.get("speed"),
        fl_psi_rad=currents.get("direction"),
        w_vel_mps=wind.get("speed"),
        beta_w_rad=wind.get("direction"),
    )
