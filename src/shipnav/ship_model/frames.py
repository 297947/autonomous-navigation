"""Coordinate conversion helpers for the project's canonical ENU frame."""

from __future__ import annotations

from math import pi
from typing import Sequence

from shipnav.schemas.navigation import ShipState


_TWO_PI = 2.0 * pi


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap an angle to [0, 2π)."""
    return float(angle_rad % _TWO_PI)


def enu_heading_to_ne(heading_enu_rad: float) -> float:
    """Convert ENU heading (CCW from East) to NE heading (CW from North)."""
    return wrap_angle_rad(pi / 2.0 - heading_enu_rad)


def ne_heading_to_enu(heading_ne_rad: float) -> float:
    """Convert NE heading (CW from North) to ENU heading (CCW from East)."""
    return wrap_angle_rad(pi / 2.0 - heading_ne_rad)


def enu_position_to_ne(x_east_m: float, y_north_m: float) -> tuple[float, float]:
    """Convert project ENU position to upstream (North, East) ordering."""
    return float(y_north_m), float(x_east_m)


def ne_position_to_enu(north_m: float, east_m: float) -> tuple[float, float]:
    """Convert upstream (North, East) position to project (East, North)."""
    return float(east_m), float(north_m)


def enu_body_state_to_ne(
    surge_mps: float, sway_port_mps: float, yaw_rate_ccw_radps: float
) -> tuple[float, float, float]:
    """Convert ENU project's body convention to upstream NE/starboard/clockwise convention."""
    return float(surge_mps), -float(sway_port_mps), -float(yaw_rate_ccw_radps)


def ne_body_state_to_enu(
    surge_mps: float, sway_starboard_mps: float, yaw_rate_cw_radps: float
) -> tuple[float, float, float]:
    """Convert upstream NE/starboard/clockwise body convention to project ENU convention."""
    return float(surge_mps), -float(sway_starboard_mps), -float(yaw_rate_cw_radps)


def colav_state_to_enu(state_ne: Sequence[float]) -> ShipState:
    """Convert COLAV [N, E, psi_NE, u, v_starboard, r_clockwise] to ShipState."""
    if len(state_ne) != 6:
        raise ValueError("COLAV ownship state must contain [N, E, psi, u, v, r].")
    north, east, psi_ne, surge, sway_ne, yaw_ne = map(float, state_ne)
    surge_enu, sway_enu, yaw_enu = ne_body_state_to_enu(surge, sway_ne, yaw_ne)
    return ShipState(
        x_m=east,
        y_m=north,
        heading_rad=ne_heading_to_enu(psi_ne),
        surge_mps=surge_enu,
        sway_mps=sway_enu,
        yaw_rate_radps=yaw_enu,
    )


def enu_rudder_to_ne(rudder_port_positive_rad: float) -> float:
    """Convert project port-positive rudder to NE/starboard-positive convention."""
    return -float(rudder_port_positive_rad)
