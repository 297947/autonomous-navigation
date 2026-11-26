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

    @classmethod
    def from_pymaneuvering_adapter(
        cls,
        adapter: Any,
        coordinate_convention: Literal["enu", "ne"] = "enu",
        method: str = "RK45",
    ) -> "ShipMMGAdapter":
        """Map a pymaneuvering MMGVessel parameter set into ShipMMG dataclasses.

        This enables a controlled *cross-implementation comparison* with the same
        principal particulars and coefficient values. It does not make the two
        hydrodynamic implementations mathematically identical: in particular,
        pymaneuvering's optional C1/C2 wake correction, wind/current/shallow-water
        terms and some equation details are not represented by ShipMMG's API.
        Use calm-water comparisons and report these model-form differences.
        """
        backend = getattr(adapter, "backend", None)
        vessel = getattr(backend, "vessel", None)
        if vessel is None:
            raise TypeError("adapter must expose a pymaneuvering MMG backend with .vessel.")

        try:
            from shipmmg.mmg_3dof import Mmg3DofBasicParams, Mmg3DofManeuveringParams
        except ImportError as exc:
            raise RuntimeError(
                "Install ShipMMG with `uv sync --extra shipmmg` before mapping parameters."
            ) from exc

        L = float(vessel.Lpp)
        B = float(vessel.B)
        draft = float(vessel.d)
        rho = float(vessel.rho)
        if min(L, B, draft, rho) <= 0:
            raise ValueError("pymaneuvering vessel particulars and water density must be positive.")

        displacement_mass = float(vessel.displ) * rho
        added_mass_scale = 0.5 * rho * (L ** 2) * draft
        added_yaw_scale = 0.5 * rho * (L ** 4) * draft
        rudder_area = vessel.A_R
        if rudder_area is None:
            if vessel.A_R_Ld_em is None:
                raise ValueError("pymaneuvering vessel must define A_R or A_R_Ld_em.")
            rudder_area = float(vessel.A_R_Ld_em) * L * draft

        gamma_minus = (
            float(vessel.gamma_R)
            if vessel.gamma_R is not None
            else float(vessel.gamma_R_minus)
        )
        gamma_plus = (
            float(vessel.gamma_R)
            if vessel.gamma_R is not None
            else float(vessel.gamma_R_plus)
        )

        basic = Mmg3DofBasicParams(
            L_pp=L,
            B=B,
            d=draft,
            x_G=float(vessel.x_G),
            D_p=float(vessel.D_p),
            m=displacement_mass,
            I_zG=displacement_mass * (0.25 * L) ** 2,
            A_R=float(rudder_area),
            η=float(vessel.eta),
            m_x=float(vessel.m_x_dash) * added_mass_scale,
            m_y=float(vessel.m_y_dash) * added_mass_scale,
            J_z=float(vessel.J_z_dash) * added_yaw_scale,
            f_α=float(vessel.f_alpha),
            ϵ=float(vessel.epsilon),
            t_R=float(vessel.t_R),
            x_R=-0.5 * L,
            a_H=float(vessel.a_H),
            x_H=float(vessel.x_H_dash) * L,
            γ_R_minus=gamma_minus,
            γ_R_plus=gamma_plus,
            l_R=float(vessel.l_R),
            κ=float(vessel.kappa),
            t_P=float(vessel.t_P),
            w_P0=float(vessel.w_P0),
            # ShipMMG's x_P is non-dimensional; pymaneuvering stores metres.
            x_P=float(vessel.x_P) / L,
        )
        maneuvering = Mmg3DofManeuveringParams(
            k_0=float(vessel.k_0),
            k_1=float(vessel.k_1),
            k_2=float(vessel.k_2),
            R_0_dash=float(vessel.R_0_dash),
            X_vv_dash=float(vessel.X_vv_dash),
            X_vr_dash=float(vessel.X_vr_dash),
            X_rr_dash=float(vessel.X_rr_dash),
            X_vvvv_dash=float(vessel.X_vvvv_dash),
            Y_v_dash=float(vessel.Y_v_dash),
            Y_r_dash=float(vessel.Y_r_dash),
            Y_vvv_dash=float(vessel.Y_vvv_dash),
            Y_vvr_dash=float(vessel.Y_vvr_dash),
            Y_vrr_dash=float(vessel.Y_vrr_dash),
            Y_rrr_dash=float(vessel.Y_rrr_dash),
            N_v_dash=float(vessel.N_v_dash),
            N_r_dash=float(vessel.N_r_dash),
            N_vvv_dash=float(vessel.N_vvv_dash),
            N_vvr_dash=float(vessel.N_vvr_dash),
            N_vrr_dash=float(vessel.N_vrr_dash),
            N_rrr_dash=float(vessel.N_rrr_dash),
        )
        result = cls(
            basic_params=basic,
            maneuvering_params=maneuvering,
            coordinate_convention=coordinate_convention,
            rho_kg_m3=rho,
            method=method,
        )
        result.parameter_mapping_notes = [
            "Shared principal particulars and MMG coefficients are mapped from the same pymaneuvering vessel.",
            "ShipMMG uses a different 3DOF equation implementation; trajectories are a cross-implementation comparison, not expected to be identical.",
            "pymaneuvering C1/C2 wake correction is not represented in ShipMMG's exponential wake model."
            if all(getattr(vessel, name, None) is not None for name in ("C_1", "C_2_plus", "C_2_minus"))
            else "pymaneuvering C1/C2 wake correction is inactive for this vessel.",
            "Wind, current and shallow-water forcing are not passed to ShipMMG by this adapter; compare in calm, deep water only.",
        ]
        if getattr(vessel, "delta_prop", None) is not None:
            result.parameter_mapping_notes.append(
                "pymaneuvering delta_prop is not represented by ShipMMG."
            )
        return result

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
