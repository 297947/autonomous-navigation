"""Adapter for ShipMMG's batch ODE API (simulate_mmg_3dof).

Project convention: ENU position (East, North), heading CCW from East, sway port-positive,
yaw rate CCW-positive. The optional NE convention converts position and body signs at this
boundary. ShipMMG's API has no wind/current forcing, so disturbed runs must use another backend.
"""
from __future__ import annotations

from math import isfinite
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
    """Use ShipMMG's solve_ivp integrator for one constant-control interval."""

    def __init__(
        self,
        basic_params: Any,
        maneuvering_params: Any,
        coordinate_convention: Literal["enu", "ne"] = "enu",
        rho_kg_m3: float = 1025.0,
        method: str = "RK45",
        simulate_fn: Callable[..., Any] | None = None,
    ) -> None:
        if coordinate_convention not in {"enu", "ne"}:
            raise ValueError("coordinate_convention must be 'enu' or 'ne'.")
        if not isfinite(rho_kg_m3) or rho_kg_m3 <= 0:
            raise ValueError("rho_kg_m3 must be finite and positive.")
        self.basic_params = basic_params
        self.maneuvering_params = maneuvering_params
        self.coordinate_convention = coordinate_convention
        self.rho_kg_m3 = float(rho_kg_m3)
        self.method = method
        self._simulate_fn = simulate_fn
        self.parameter_mapping_notes: list[str] = []

    @classmethod
    def from_parameter_dicts(
        cls,
        basic_parameters: dict[str, Any],
        maneuvering_parameters: dict[str, Any],
        coordinate_convention: Literal["enu", "ne"] = "enu",
        rho_kg_m3: float = 1025.0,
        method: str = "RK45",
    ) -> "ShipMMGAdapter":
        """Construct upstream parameter dataclasses from explicit parameter mappings."""
        for group_name, parameters in (
            ("basic_parameters", basic_parameters),
            ("maneuvering_parameters", maneuvering_parameters),
        ):
            for name, value in parameters.items():
                if isinstance(value, bool) or not isinstance(value, (int, float, np.number)):
                    raise ValueError(f"{group_name}.{name} must be a numeric value.")
                if not isfinite(float(value)):
                    raise ValueError(f"{group_name}.{name} must be finite.")
        positive_basic = ("L_pp", "B", "d", "D_p", "m", "I_zG", "A_R", "η")
        for name in positive_basic:
            if name not in basic_parameters:
                raise ValueError(f"basic_parameters.{name} is required.")
            if float(basic_parameters[name]) <= 0:
                raise ValueError(f"basic_parameters.{name} must be positive.")
        nonnegative_added = ("m_x", "m_y", "J_z")
        for name in nonnegative_added:
            if name not in basic_parameters:
                raise ValueError(f"basic_parameters.{name} is required.")
            if float(basic_parameters[name]) < 0:
                raise ValueError(f"basic_parameters.{name} must be non-negative.")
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

    @staticmethod
    def _required_float(vessel: Any, name: str) -> float:
        value = getattr(vessel, name, None)
        if value is None:
            raise ValueError(f"pymaneuvering vessel parameter {name!r} is required for ShipMMG mapping.")
        result = float(value)
        if not isfinite(result):
            raise ValueError(f"pymaneuvering vessel parameter {name!r} must be finite.")
        return result

    @classmethod
    def from_pymaneuvering_adapter(
        cls,
        adapter: Any,
        coordinate_convention: Literal["enu", "ne"] = "enu",
        method: str = "RK45",
        *,
        x_R_over_Lpp: float | None = None,
    ) -> "ShipMMGAdapter":
        """Map a pymaneuvering MMGVessel into ShipMMG dataclasses.

        x_R is required explicitly because pymaneuvering's MMGVessel does not expose it
        as a parameter field. Its inspected yaw-moment equation hard-codes a rudder arm
        of -0.5*Lpp; ShipMMG's KVLCC2 example uses the same ratio. Do not infer x_R from
        l_R (an effective-flow parameter). For a target ship with a different rudder
        arm, pymaneuvering's upstream equation must be adapted or another backend selected.
        """
        backend = getattr(adapter, "backend", None)
        vessel = getattr(backend, "vessel", None)
        if vessel is None:
            raise TypeError("adapter must expose a pymaneuvering MMG backend with .vessel.")
        if x_R_over_Lpp is None or not isfinite(float(x_R_over_Lpp)):
            raise ValueError(
                "x_R_over_Lpp must be supplied explicitly; it is not a pymaneuvering MMGVessel field."
            )
        if abs(float(x_R_over_Lpp) + 0.5) > 1e-9:
            raise ValueError(
                "This paired pymaneuvering-to-ShipMMG mapping only supports x_R/Lpp=-0.5, "
                "because the inspected pymaneuvering yaw-moment equation hard-codes that arm. "
                "A different target-ship rudder arm requires modifying the upstream pymaneuvering equation first."
            )
        try:
            from shipmmg.mmg_3dof import Mmg3DofBasicParams, Mmg3DofManeuveringParams
        except ImportError as exc:
            raise RuntimeError(
                "Install ShipMMG with `uv sync --extra shipmmg` before mapping parameters."
            ) from exc

        L = cls._required_float(vessel, "Lpp")
        B = cls._required_float(vessel, "B")
        draft = cls._required_float(vessel, "d")
        rho = cls._required_float(vessel, "rho")
        if min(L, B, draft, rho) <= 0:
            raise ValueError("pymaneuvering vessel particulars and water density must be positive.")

        displacement_volume = cls._required_float(vessel, "displ")
        displacement_mass = displacement_volume * rho
        added_mass_scale = 0.5 * rho * L**2 * draft
        added_yaw_scale = 0.5 * rho * L**4 * draft

        rudder_area_value = getattr(vessel, "A_R", None)
        if rudder_area_value is None:
            rudder_area_ld = getattr(vessel, "A_R_Ld_em", None)
            if rudder_area_ld is None:
                raise ValueError("pymaneuvering vessel must define A_R or A_R_Ld_em.")
            rudder_area_value = float(rudder_area_ld) * L * draft
        rudder_area = float(rudder_area_value)
        if not isfinite(rudder_area) or rudder_area <= 0:
            raise ValueError("Mapped rudder area must be finite and positive.")

        gamma_single = getattr(vessel, "gamma_R", None)
        if gamma_single is not None:
            gamma_minus = gamma_plus = float(gamma_single)
            if not isfinite(gamma_minus):
                raise ValueError("pymaneuvering gamma_R must be finite.")
        else:
            gamma_minus = cls._required_float(vessel, "gamma_R_minus")
            gamma_plus = cls._required_float(vessel, "gamma_R_plus")

        basic = Mmg3DofBasicParams(
            L_pp=L,
            B=B,
            d=draft,
            x_G=cls._required_float(vessel, "x_G"),
            D_p=cls._required_float(vessel, "D_p"),
            m=displacement_mass,
            # Matches pymaneuvering MMGModel's rigid-body yaw inertia assumption.
            I_zG=displacement_mass * (0.25 * L) ** 2,
            A_R=rudder_area,
            η=cls._required_float(vessel, "eta"),
            m_x=cls._required_float(vessel, "m_x_dash") * added_mass_scale,
            m_y=cls._required_float(vessel, "m_y_dash") * added_mass_scale,
            J_z=cls._required_float(vessel, "J_z_dash") * added_yaw_scale,
            f_α=cls._required_float(vessel, "f_alpha"),
            ϵ=cls._required_float(vessel, "epsilon"),
            t_R=cls._required_float(vessel, "t_R"),
            x_R=float(x_R_over_Lpp) * L,
            a_H=cls._required_float(vessel, "a_H"),
            x_H=cls._required_float(vessel, "x_H_dash") * L,
            γ_R_minus=gamma_minus,
            γ_R_plus=gamma_plus,
            l_R=cls._required_float(vessel, "l_R"),
            κ=cls._required_float(vessel, "kappa"),
            t_P=cls._required_float(vessel, "t_P"),
            w_P0=cls._required_float(vessel, "w_P0"),
            # pymaneuvering stores x_P in metres; ShipMMG expects x_P/Lpp.
            x_P=cls._required_float(vessel, "x_P") / L,
        )
        maneuvering = Mmg3DofManeuveringParams(
            k_0=cls._required_float(vessel, "k_0"),
            k_1=cls._required_float(vessel, "k_1"),
            k_2=cls._required_float(vessel, "k_2"),
            R_0_dash=cls._required_float(vessel, "R_0_dash"),
            X_vv_dash=cls._required_float(vessel, "X_vv_dash"),
            X_vr_dash=cls._required_float(vessel, "X_vr_dash"),
            X_rr_dash=cls._required_float(vessel, "X_rr_dash"),
            X_vvvv_dash=cls._required_float(vessel, "X_vvvv_dash"),
            Y_v_dash=cls._required_float(vessel, "Y_v_dash"),
            Y_r_dash=cls._required_float(vessel, "Y_r_dash"),
            Y_vvv_dash=cls._required_float(vessel, "Y_vvv_dash"),
            Y_vvr_dash=cls._required_float(vessel, "Y_vvr_dash"),
            Y_vrr_dash=cls._required_float(vessel, "Y_vrr_dash"),
            Y_rrr_dash=cls._required_float(vessel, "Y_rrr_dash"),
            N_v_dash=cls._required_float(vessel, "N_v_dash"),
            N_r_dash=cls._required_float(vessel, "N_r_dash"),
            N_vvv_dash=cls._required_float(vessel, "N_vvv_dash"),
            N_vvr_dash=cls._required_float(vessel, "N_vvr_dash"),
            N_vrr_dash=cls._required_float(vessel, "N_vrr_dash"),
            N_rrr_dash=cls._required_float(vessel, "N_rrr_dash"),
        )
        result = cls(
            basic_params=basic,
            maneuvering_params=maneuvering,
            coordinate_convention=coordinate_convention,
            rho_kg_m3=rho,
            method=method,
        )
        result.parameter_mapping_notes = [
            "Principal particulars and mapped MMG coefficients originate from the same pymaneuvering vessel.",
            f"x_R/Lpp={float(x_R_over_Lpp):.6g} was supplied explicitly; pymaneuvering MMGVessel has no x_R field.",
            "The inspected pymaneuvering yaw-moment equation hard-codes x_R/Lpp=-0.5; ShipMMG's KVLCC2 example uses the same ratio.",
            "If the target ship has a different rudder longitudinal arm, pymaneuvering requires an upstream equation modification or a different backend.",
            "ShipMMG and pymaneuvering use different MMG equation details; paired trajectories are not expected to be identical.",
            "pymaneuvering C1/C2 wake correction is not represented in ShipMMG's exponential wake model."
            if all(getattr(vessel, name, None) is not None for name in ("C_1", "C_2_plus", "C_2_minus"))
            else "pymaneuvering C1/C2 wake correction is inactive for this vessel.",
            "Wind, current and shallow-water forcing are not passed to ShipMMG; cross-backend comparison is calm-water/deep-water only.",
        ]
        if getattr(vessel, "delta_prop", None) is not None:
            result.parameter_mapping_notes.append("pymaneuvering delta_prop is not represented by ShipMMG.")
        return result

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
        if not isfinite(time_step_s) or time_step_s <= 0:
            raise ValueError("time_step_s must be finite and positive.")
        if not isfinite(propeller_rps) or propeller_rps < 0:
            raise ValueError("propeller_rps must be finite and non-negative.")
        if not isfinite(rudder_angle_rad):
            raise ValueError("rudder_angle_rad must be finite.")
        state_values = np.asarray(
            [state.x_m, state.y_m, state.heading_rad, state.surge_mps,
             state.sway_mps, state.yaw_rate_radps],
            dtype=float,
        )
        if not np.all(np.isfinite(state_values)):
            raise ValueError("ShipState values must all be finite.")
        if environment is not None:
            raise NotImplementedError(
                "The inspected ShipMMG simulate_mmg_3dof API has no wind/current forcing. "
                "Use PymaneuveringAdapter for environmental disturbance cases."
            )

        if self.coordinate_convention == "enu":
            x0, y0, psi0 = state.x_m, state.y_m, state.heading_rad
            v0, r0, delta = state.sway_mps, state.yaw_rate_radps, rudder_angle_rad
        else:
            x0, y0 = state.y_m, state.x_m
            psi0 = enu_heading_to_ne(state.heading_rad)
            v0, r0 = -state.sway_mps, -state.yaw_rate_radps
            delta = enu_rudder_to_ne(rudder_angle_rad)

        solution = self._get_simulate_fn()(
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
            raise RuntimeError(
                f"ShipMMG integration failed: {getattr(solution, 'message', 'unknown error')}"
            )
        if getattr(solution, "y", None) is None:
            raise RuntimeError("ShipMMG returned no state array.")
        solution_times = getattr(solution, "t", None)
        if solution_times is not None and len(solution_times) and abs(
            float(solution_times[-1]) - float(time_step_s)
        ) > 1e-7:
            raise RuntimeError("ShipMMG integrator did not reach the requested time step.")
        solution_y = np.asarray(solution.y, dtype=float)
        if solution_y.ndim != 2 or solution_y.shape[0] < 6 or solution_y.shape[1] < 1:
            raise RuntimeError(f"Unexpected ShipMMG solution shape: {solution_y.shape}.")
        final_state = solution_y[:6, -1]
        if not np.all(np.isfinite(final_state)):
            raise RuntimeError("ShipMMG returned a non-finite final state.")
        surge, sway, yaw_rate, x_final, y_final, heading = map(float, final_state)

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
