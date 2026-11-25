"""Structural adapter for the COLAV Simulator IModel contract.

COLAV Simulator uses [North, East, psi_NE, u, v_starboard, r_clockwise].
The upstream pymaneuvering MMG model uses the same state convention. The model
input is [rudder_angle_rad, propeller_rps], not generalized forces [X,Y,N].
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np

from shipnav.ship_model.pymaneuvering_adapter import (
    PymaneuveringAdapter,
    PymaneuveringEnvironment,
)
from shipnav.simulation.disturbances import colav_disturbance_to_pymaneuvering


@dataclass(frozen=True)
class ColavShipModelParams:
    """The parameter fields that COLAV Simulator's Ship class reads from IModel."""

    length: float
    width: float
    draft: float
    U_min: float
    U_max: float
    r_max: float

    def __post_init__(self) -> None:
        if min(self.length, self.width, self.draft, self.U_max, self.r_max) <= 0:
            raise ValueError("Ship geometry and upper speed/turn-rate limits must be positive.")
        if self.U_min < 0 or self.U_min >= self.U_max:
            raise ValueError("U_min must be non-negative and less than U_max.")


class PymaneuveringColavModel:
    """Expose a pymaneuvering MMG model through COLAV Simulator's IModel shape."""

    _n_x = 6
    _n_u = 2

    def __init__(
        self,
        backend: Any,
        rudder_limit_rad: float,
        propeller_rps_min: float,
        propeller_rps_max: float,
        disturbance_provider: Callable[[object | None], PymaneuveringEnvironment | None] | None = None,
        ship_params: ColavShipModelParams | None = None,
    ):
        if not callable(getattr(backend, "dynamics", None)):
            raise TypeError("backend must expose pymaneuvering's dynamics(...) method.")
        if rudder_limit_rad <= 0:
            raise ValueError("rudder_limit_rad must be positive.")
        if propeller_rps_min < 0 or propeller_rps_max <= propeller_rps_min:
            raise ValueError("Invalid propeller revolution bounds.")
        self.backend = backend
        self.rudder_limit_rad = float(rudder_limit_rad)
        self.propeller_rps_min = float(propeller_rps_min)
        self.propeller_rps_max = float(propeller_rps_max)
        self.disturbance_provider = disturbance_provider
        self.params = ship_params

    @classmethod
    def from_adapter(
        cls,
        adapter: PymaneuveringAdapter,
        *,
        rudder_limit_rad: float,
        propeller_rps_min: float,
        propeller_rps_max: float,
        max_speed_mps: float,
        max_turn_rate_radps: float,
        min_speed_mps: float = 0.0,
        disturbance_provider=None,
    ) -> "PymaneuveringColavModel":
        """Build from an already-configured pymaneuvering adapter and explicit ship limits."""
        vessel = getattr(adapter.backend, "vessel", None)
        if vessel is None:
            raise ValueError("The pymaneuvering backend does not expose calibrated vessel particulars.")
        params = ColavShipModelParams(
            length=float(vessel.Lpp),
            width=float(vessel.B),
            draft=float(vessel.d),
            U_min=float(min_speed_mps),
            U_max=float(max_speed_mps),
            r_max=float(max_turn_rate_radps),
        )
        return cls(
            backend=adapter.backend,
            rudder_limit_rad=rudder_limit_rad,
            propeller_rps_min=propeller_rps_min,
            propeller_rps_max=propeller_rps_max,
            disturbance_provider=disturbance_provider,
            ship_params=params,
        )

    @property
    def dims(self) -> tuple[int, int]:
        return self._n_x, self._n_u

    def dynamics(self, xs: np.ndarray, u: np.ndarray, w: object | None = None) -> np.ndarray:
        """Return derivatives for [N,E,psi,u,v,r] under [rudder,nps] control."""
        state = np.asarray(xs, dtype=float).reshape(-1)
        control = np.asarray(u, dtype=float).reshape(-1)
        if state.size != 6:
            raise ValueError("COLAV state must have six elements [N,E,psi,u,v,r].")
        if control.size != 2:
            raise ValueError("Control must have two elements [rudder_angle_rad, propeller_rps].")

        north, east, psi, surge, sway, yaw_rate = state
        rudder_angle, propeller_rps = control
        if abs(rudder_angle) > self.rudder_limit_rad + 1e-9:
            raise ValueError("Rudder angle exceeds configured bounds.")
        if not self.propeller_rps_min <= propeller_rps <= self.propeller_rps_max:
            raise ValueError("Propeller speed exceeds configured bounds.")

        if self.disturbance_provider is not None:
            environment = self.disturbance_provider(w)
        else:
            environment = colav_disturbance_to_pymaneuvering(w)
        if environment is None:
            env_kwargs = {"h": None, "fl_psi": None, "fl_vel": None, "w_vel": None, "beta_w": None}
        else:
            if not isinstance(environment, PymaneuveringEnvironment):
                raise TypeError("disturbance_provider must return PymaneuveringEnvironment or None.")
            env_kwargs = {
                "h": environment.water_depth_m,
                "fl_psi": environment.fl_psi_rad,
                "fl_vel": environment.fl_vel_mps,
                "w_vel": environment.w_vel_mps,
                "beta_w": environment.beta_w_rad,
            }

        u_dot, v_dot, r_dot = self.backend.dynamics(
            X=np.asarray([surge, sway, yaw_rate], dtype=float),
            psi=float(psi),
            delta=float(rudder_angle),
            nps=float(propeller_rps),
            **env_kwargs,
        )
        north_dot = surge * np.cos(psi) - sway * np.sin(psi)
        east_dot = surge * np.sin(psi) + sway * np.cos(psi)
        return np.asarray([north_dot, east_dot, yaw_rate, u_dot, v_dot, r_dot], dtype=float)

    def bounds(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Return (lbu, ubu, lbx, ubx), as required by COLAV Simulator IModel."""
        lbu = np.asarray([-self.rudder_limit_rad, self.propeller_rps_min], dtype=float)
        ubu = np.asarray([self.rudder_limit_rad, self.propeller_rps_max], dtype=float)
        if self.params is None:
            lbx = np.full(6, -np.inf, dtype=float)
            ubx = np.full(6, np.inf, dtype=float)
        else:
            lbx = np.asarray([-np.inf, -np.inf, -np.inf, -self.params.U_max, -self.params.U_max, -self.params.r_max])
            ubx = np.asarray([np.inf, np.inf, np.inf, self.params.U_max, self.params.U_max, self.params.r_max])
        return lbu, ubu, lbx, ubx

    def as_colav_model(self) -> Any:
        """Return a real IModel subclass; ship limits are mandatory for simulator integration."""
        if self.params is None:
            raise ValueError(
                "COLAV Ship integration requires explicit ship_params (geometry, U_min/U_max, r_max). "
                "Do not infer maneuvering limits from a benchmark model."
            )
        try:
            from colav_simulator.core.models import IModel
        except ImportError as exc:
            raise RuntimeError(
                "Install on Python 3.11 with `uv sync --extra colav` (upstream requires Python <3.12)."
            ) from exc

        class _ColavModel(PymaneuveringColavModel, IModel):
            pass

        return _ColavModel(
            backend=self.backend,
            rudder_limit_rad=self.rudder_limit_rad,
            propeller_rps_min=self.propeller_rps_min,
            propeller_rps_max=self.propeller_rps_max,
            disturbance_provider=self.disturbance_provider,
            ship_params=self.params,
        )
