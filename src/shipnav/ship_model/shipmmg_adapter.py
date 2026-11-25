"""Adapter for ShipMMG's batch ODE API (`simulate_mmg_3dof`).

The upstream EOM uses a generic planar frame with x_dot = u cos(psi) - v sin(psi)
and y_dot = u sin(psi) + v cos(psi). The adapter defaults to interpreting this as
project ENU (x=East, y=North, heading CCW from East, sway port-positive). Select
`coordinate_convention="ne"` only when an upstream scenario explicitly uses
North-East axes. Verify straight-ahead and rudder-turn signs against the upstream
benchmark before using the backend in research experiments.
"""

from __future__ import annotations

from typing import Any, Callable, Literal

import numpy as np

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.frames import (
    enu_heading_to_ne,
    enu_rudder_to_ne,
    ne_body_state_to_enu,
    ne_heading_to_enu,
    ne_position_to_enu,
)


class ShipMMGAdapter:
    """Use ShipMMG's trajectory integrator for one constant-control time step.

    `basic_params` and `maneuvering_params` must be upstream parameter dataclasses.
    Project rudder angle is positive to port. For NE convention, lateral velocity,
    yaw rate, and rudder input signs are converted to upstream starboard/clockwise.
    """

    def __init__(
        self,
        basic_params: Any,
        maneuvering_params: Any,
        coordinate_convention: Literal["enu", "ne"] = "enu",
        rho_kg_m3: float = 1025.0,
        method: str = "RK45",
        simulate_fn: Callable[..., Any] | None = None,
    ):
        if coordinate_convention not in {"enu", "ne"}:
            raise ValueError("coordinate_convention must be 'enu' or 'ne'.")
        if rho_kg_m3 <= 0:
            raise ValueError("rho_kg_m3 must be positive.")
        self.basic_params = basic_params
        self.maneuvering_params = maneuvering_params
        self.coordinate_convention = coordinate_convention
        self.rho_kg_m3 = float(rho_kg_m3)
        self.method = method
        self._simulate_fn = simulate_fn

    @classmethod
    def from_parameter_dicts(
        cls,
        basic_parameters: dict[str, Any],
        maneuvering_parameters: dict[str, Any],
        coordinate_convention: Literal["enu", "ne"] = "enu",
        rho_kg_m3: float = 1025.0,
        method: str = "RK45",
    ) -> "ShipMMGAdapter":
        """Construct upstream parameter dataclasses from validated mappings."""
        try:
            from shipmmg.mmg_3dof import Mmg3DofBasicParams, Mmg3DofManeuveringParams
        except ImportError as exc:
            raise RuntimeError(
                "Install the pinned optional dependency with `uv sync --extra shipmmg`."
            ) from exc
        return cls(
            basic_params=Mmg3DofBasicParams(**basic_parameters),
            maneuvering_params=Mmg3DofManeuveringParams(**maneuvering_parameters),
            coordinate_convention=coordinate_convention,
            rho_kg_m3=rho_kg_m3,
            method=method,
        )

    def _get_simulate_fn(self) -> Callable[..., Any]:
        if self._simulate_fn is None:
            try:
                from shipmmg.mmg_3dof import simulate_mmg_3dof
            except ImportError as exc:
                raise RuntimeError(
                    "Install the pinned optional dependency with `uv sync --extra shipmmg`."
                ) from exc
            self._simulate_fn = simulate_mmg_3dof
        return self._simulate_fn

    def step(
        self,
        state: ShipState,
        rudder_angle_rad: float,
        propeller_rps: float,
        time_step_s: float,
        environment: object | None = None,
    ) -> ShipState:
        if time_step_s <= 0:
            raise ValueError("time_step_s must be positive.")
        if propeller_rps < 0:
            raise ValueError("propeller_rps must be non-negative.")
        if environment is not None:
            raise NotImplementedError(
                "The inspected ShipMMG simulate_mmg_3dof API does not expose wind/current "
                "forcing. Use PymaneuveringAdapter for those disturbance cases."
            )

        if self.coordinate_convention == "enu":
            x0, y0, psi0 = state.x_m, state.y_m, state.heading_rad
            v0, r0, delta = state.sway_mps, state.yaw_rate_radps, rudder_angle_rad
        else:
            x0, y0 = state.y_m, state.x_m
            psi0 = enu_heading_to_ne(state.heading_rad)
            v0, r0 = -state.sway_mps, -state.yaw_rate_radps
            delta = enu_rudder_to_ne(rudder_angle_rad)

        simulate = self._get_simulate_fn()
        solution = simulate(
            basic_params=self.basic_params,
            maneuvering_params=self.maneuvering_params,
            time_list=[0.0, float(time_step_s)],
            δ_list=[float(delta), float(delta)],
            nps_list=[float(propeller_rps), float(propeller_rps)],
            u0=float(state.surge_mps),
            v0=float(v0),
            r0=float(r0),
            x0=float(x0),
            y0=float(y0),
            ψ0=float(psi0),
            ρ=self.rho_kg_m3,
            method=self.method,
            t_eval=[float(time_step_s)],
        )
        if not bool(getattr(solution, "success", False)):
            raise RuntimeError(f"ShipMMG integration failed: {getattr(solution, 'message', 'unknown error')}")
        final_state = np.asarray(solution.y, dtype=float)[:, -1]
        if final_state.size < 6:
            raise RuntimeError("Unexpected ShipMMG solution state dimension.")
        surge, sway, yaw_rate, x_final, y_final, heading = map(float, final_state[:6])

        if self.coordinate_convention == "enu":
            x_east, y_north = x_final, y_final
            sway_enu, yaw_enu = sway, yaw_rate
            heading_enu = heading
        else:
            x_east, y_north = ne_position_to_enu(x_final, y_final)
            _, sway_enu, yaw_enu = ne_body_state_to_enu(surge, sway, yaw_rate)
            heading_enu = ne_heading_to_enu(heading)

        return ShipState(
            x_m=x_east,
            y_m=y_north,
            heading_rad=heading_enu,
            surge_mps=surge,
            sway_mps=sway_enu,
            yaw_rate_radps=yaw_enu,
        )
