"""Adapter for nikpau/pymaneuvering v2.x.

The upstream v2 API exposes `Vessel(...).pstep(...)`, returning updated body velocities
and earth-fixed pose [North, East, psi]. This adapter keeps the research project in ENU
and performs all frame/sign conversions at this boundary.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Any, Mapping

import numpy as np

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.upstream_patches import apply_installed_pymaneuvering_patches
from shipnav.ship_model.frames import (
    enu_body_state_to_ne,
    enu_heading_to_ne,
    enu_position_to_ne,
    enu_rudder_to_ne,
    ne_body_state_to_enu,
    ne_heading_to_enu,
    ne_position_to_enu,
)


@dataclass(frozen=True)
class PymaneuveringEnvironment:
    """Environmental inputs in the upstream global NE angular convention.

    `fl_psi_rad` and `beta_w_rad` are global NE directions in radians, not ENU angles
    and not relative bearings. Use `from_enu()` when the directions originate in the
    project's ENU frame. The underlying upstream MMG code subtracts vessel heading
    internally when forming relative current/wind angles.
    """

    water_depth_m: float | None = None
    fl_vel_mps: float | None = None
    fl_psi_rad: float | None = None
    w_vel_mps: float | None = None
    beta_w_rad: float | None = None

    def __post_init__(self) -> None:
        if self.fl_vel_mps is not None:
            if self.fl_vel_mps < 0 or not isfinite(self.fl_vel_mps):
                raise ValueError("Current speed must be finite and non-negative.")
            if self.fl_psi_rad is None:
                raise ValueError("Current direction fl_psi_rad is required when current speed is set.")
        if self.fl_psi_rad is not None and not isfinite(self.fl_psi_rad):
            raise ValueError("Current direction fl_psi_rad must be finite.")
        if self.w_vel_mps is not None:
            if self.w_vel_mps < 0 or not isfinite(self.w_vel_mps):
                raise ValueError("Wind speed must be finite and non-negative.")
            if self.beta_w_rad is None:
                raise ValueError("Wind direction beta_w_rad is required when wind speed is set.")
        if self.beta_w_rad is not None and not isfinite(self.beta_w_rad):
            raise ValueError("Wind direction beta_w_rad must be finite.")
        if self.water_depth_m is not None and (
            self.water_depth_m <= 0 or not isfinite(self.water_depth_m)
        ):
            raise ValueError("Water depth must be finite and positive.")

    @classmethod
    def from_enu(
        cls,
        *,
        water_depth_m: float | None = None,
        current_speed_mps: float | None = None,
        current_direction_enu_rad: float | None = None,
        wind_speed_mps: float | None = None,
        wind_direction_enu_rad: float | None = None,
    ) -> "PymaneuveringEnvironment":
        """Create upstream environment inputs from project ENU directions."""
        if current_speed_mps is not None and current_direction_enu_rad is None:
            raise ValueError("current_direction_enu_rad is required with current_speed_mps.")
        if wind_speed_mps is not None and wind_direction_enu_rad is None:
            raise ValueError("wind_direction_enu_rad is required with wind_speed_mps.")
        return cls(
            water_depth_m=water_depth_m,
            fl_vel_mps=current_speed_mps,
            fl_psi_rad=(
                enu_heading_to_ne(current_direction_enu_rad)
                if current_direction_enu_rad is not None else None
            ),
            w_vel_mps=wind_speed_mps,
            beta_w_rad=(
                enu_heading_to_ne(wind_direction_enu_rad)
                if wind_direction_enu_rad is not None else None
            ),
        )


class PymaneuveringAdapter:
    """Single-step adapter around the upstream pymaneuvering MMG model."""

    def __init__(self, vessel: Any | None = None, vessel_type: str | None = None) -> None:
        if vessel is None and vessel_type is None:
            raise ValueError(
                "Select an explicit benchmark preset (e.g. vessel_type='KVLCC2_FULL') "
                "or construct the adapter from target-vessel parameters. No preset is "
                "silently selected because KVLCC2_L64 is a 1:5 scale model."
            )
        if vessel is None:
            apply_installed_pymaneuvering_patches()
            try:
                from pymaneuvering import VTYPE, Vessel
            except ImportError as exc:
                raise RuntimeError(
                    "Install the pinned optional dependency with `uv sync --extra pymaneuvering`."
                ) from exc
            try:
                vessel = Vessel(new_from=getattr(VTYPE, vessel_type))
            except AttributeError as exc:
                raise ValueError(f"Unknown pymaneuvering VTYPE: {vessel_type}") from exc
        if not callable(getattr(vessel, "pstep", None)):
            raise TypeError("pymaneuvering vessel must expose pstep(**kwargs).")
        self._vessel = vessel

    @property
    def backend(self) -> Any:
        """Expose the upstream MMGModel for adapters that need its dynamics API."""
        return self._vessel

    @classmethod
    def from_preset(cls, vessel_type: str) -> "PymaneuveringAdapter":
        """Load an explicit upstream preset; benchmark presets are not target-ship data."""
        return cls(vessel_type=vessel_type)

    @classmethod
    def from_custom_mmg_vessel(cls, parameters: Mapping[str, Any]) -> "PymaneuveringAdapter":
        """Construct the upstream MMGModel from a complete MMGVessel parameter mapping."""
        apply_installed_pymaneuvering_patches()
        try:
            from pymaneuvering import MMGModel, MMGVessel
        except ImportError as exc:
            raise RuntimeError(
                "Install the pinned optional dependency with `uv sync --extra pymaneuvering`."
            ) from exc
        vessel_parameters = dict(parameters)
        upstream_vessel = MMGVessel(**vessel_parameters)
        return cls(vessel=MMGModel(vessel=upstream_vessel))

    @classmethod
    def from_minimal_vessel(
        cls,
        parameters: Mapping[str, Any],
        rho_kg_m3: float = 1025.0,
    ) -> "PymaneuveringAdapter":
        """Use the upstream empirical calibrator to estimate an MMGVessel.

        This is an initial parameter estimate only. The upstream calibrator prompts
        interactively if `f_alpha` is omitted, so this adapter rejects that case
        rather than allowing a server-side process to block on stdin.
        """
        if rho_kg_m3 <= 0 or not isfinite(rho_kg_m3):
            raise ValueError("rho_kg_m3 must be finite and positive.")
        apply_installed_pymaneuvering_patches()
        try:
            from pymaneuvering.mmg.dynamics import MMGModel, calibrate
            from pymaneuvering.utils.common import MinimalVessel
        except ImportError as exc:
            raise RuntimeError(
                "Install the pinned optional dependency with `uv sync --extra pymaneuvering`."
            ) from exc
        minimal_parameters = dict(parameters)
        if minimal_parameters.get("f_alpha") is None:
            raise ValueError(
                "MinimalVessel.f_alpha must be supplied to avoid upstream interactive input."
            )
        minimal_vessel = MinimalVessel(**minimal_parameters)
        calibrated_vessel = calibrate(minimal_vessel, rho=rho_kg_m3)
        return cls(vessel=MMGModel(vessel=calibrated_vessel))

    def step(
        self,
        state: ShipState,
        rudder_angle_rad: float,
        propeller_rps: float,
        time_step_s: float,
        *,
        environment: PymaneuveringEnvironment | None = None,
    ) -> ShipState:
        if time_step_s <= 0 or not isfinite(time_step_s):
            raise ValueError("time_step_s must be finite and positive.")
        if propeller_rps < 0 or not isfinite(propeller_rps):
            raise ValueError("propeller_rps must be finite and non-negative.")
        if not isfinite(rudder_angle_rad):
            raise ValueError("rudder_angle_rad must be finite.")

        if environment is not None and not isinstance(environment, PymaneuveringEnvironment):
            raise TypeError("environment must be a PymaneuveringEnvironment instance.")
        state_values = np.asarray(
            [state.x_m, state.y_m, state.heading_rad, state.surge_mps,
             state.sway_mps, state.yaw_rate_radps],
            dtype=float,
        )
        if not np.all(np.isfinite(state_values)):
            raise ValueError("ShipState values must all be finite.")
        env = environment or PymaneuveringEnvironment()
        north, east = enu_position_to_ne(state.x_m, state.y_m)
        surge, sway_starboard, yaw_clockwise = enu_body_state_to_ne(
            state.surge_mps, state.sway_mps, state.yaw_rate_radps
        )
        new_uvr, new_eta = self._vessel.pstep(
            X=np.asarray([surge, sway_starboard, yaw_clockwise], dtype=float),
            pos=(north, east),
            dT=float(time_step_s),
            nps=float(propeller_rps),
            delta=enu_rudder_to_ne(rudder_angle_rad),
            psi=enu_heading_to_ne(state.heading_rad),
            water_depth=env.water_depth_m,
            w_vel=env.w_vel_mps,
            beta_w=env.beta_w_rad,
            fl_vel=env.fl_vel_mps,
            fl_psi=env.fl_psi_rad,
        )
        uvr = np.asarray(new_uvr, dtype=float).reshape(-1)
        eta = np.asarray(new_eta, dtype=float).reshape(-1)
        if uvr.size != 3 or eta.size != 3:
            raise RuntimeError(
                "Unexpected pymaneuvering pstep output; expected uvr[3] and eta[N,E,psi][3]."
            )
        if not np.all(np.isfinite(uvr)) or not np.all(np.isfinite(eta)):
            raise RuntimeError("pymaneuvering pstep returned non-finite state values.")
        x_east, y_north = ne_position_to_enu(float(eta[0]), float(eta[1]))
        surge_enu, sway_port, yaw_ccw = ne_body_state_to_enu(*map(float, uvr))
        return ShipState(
            x_m=x_east,
            y_m=y_north,
            heading_rad=ne_heading_to_enu(float(eta[2])),
            surge_mps=surge_enu,
            sway_mps=sway_port,
            yaw_rate_radps=yaw_ccw,
        )
