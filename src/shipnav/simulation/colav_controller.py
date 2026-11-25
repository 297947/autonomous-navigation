"""Two-actuator rudder/propeller controller for the COLAV + pymaneuvering MMG bridge."""
from __future__ import annotations

from math import hypot, isfinite
from typing import Any

import numpy as np



class PymaneuveringColavController:
    """Map COLAV 9-state references to [rudder angle, propeller rps].

    This is a transparent baseline controller, not a tuned ship autopilot. Its gains,
    rudder limit, propeller limits and speed schedule must be calibrated for the target ship.
    COLAV/Pymaneuvering convention is NE: positive heading and yaw are clockwise,
    and positive rudder angle commands a starboard turn.
    """

    def __init__(
        self,
        backend: Any,
        *,
        rudder_limit_rad: float,
        propeller_rps_min: float,
        propeller_rps_max: float,
        heading_kp: float = 0.8,
        yaw_rate_kd: float = 1.5,
        speed_kp: float = 0.15,
        speed_ki: float = 0.01,
        max_speed_integral: float = 30.0,
    ) -> None:
        if not callable(getattr(backend, "nps_from_u", None)):
            raise TypeError("backend must expose pymaneuvering MMGModel.nps_from_u(u).")
        if rudder_limit_rad <= 0 or propeller_rps_min < 0 or propeller_rps_max <= propeller_rps_min:
            raise ValueError("Invalid rudder or propeller limits.")
        if min(heading_kp, yaw_rate_kd, speed_kp, speed_ki, max_speed_integral) < 0:
            raise ValueError("Controller gains and integral limit must be non-negative.")
        self.backend = backend
        self.rudder_limit_rad = float(rudder_limit_rad)
        self.propeller_rps_min = float(propeller_rps_min)
        self.propeller_rps_max = float(propeller_rps_max)
        self.heading_kp = float(heading_kp)
        self.yaw_rate_kd = float(yaw_rate_kd)
        self.speed_kp = float(speed_kp)
        self.speed_ki = float(speed_ki)
        self.max_speed_integral = float(max_speed_integral)
        self._speed_error_integral = 0.0

    def reset(self) -> None:
        self._speed_error_integral = 0.0

    def compute_inputs(self, refs: np.ndarray, xs: np.ndarray, dt: float) -> np.ndarray:
        references = np.asarray(refs, dtype=float).reshape(-1)
        state = np.asarray(xs, dtype=float).reshape(-1)
        if references.size != 9:
            raise ValueError("COLAV references must have 9 elements.")
        if state.size != 6:
            raise ValueError("COLAV state must have 6 elements.")
        if dt < 0 or not isfinite(dt):
            raise ValueError("dt must be finite and non-negative.")
        if not np.all(np.isfinite(references)) or not np.all(np.isfinite(state)):
            raise ValueError("References and state must be finite.")

        heading_error = float((references[2] - state[2] + np.pi) % (2.0 * np.pi) - np.pi)
        yaw_rate_error = float(state[5] - references[5])
        rudder = self.heading_kp * heading_error - self.yaw_rate_kd * yaw_rate_error
        rudder = float(np.clip(rudder, -self.rudder_limit_rad, self.rudder_limit_rad))

        desired_speed = max(0.0, hypot(float(references[3]), float(references[4])))
        actual_speed = hypot(float(state[3]), float(state[4]))
        speed_error = desired_speed - actual_speed
        feedforward = float(self.backend.nps_from_u(max(float(references[3]), 0.0))) if desired_speed > 1e-3 else self.propeller_rps_min
        if not isfinite(feedforward):
            raise RuntimeError("pymaneuvering nps_from_u returned a non-finite value.")

        candidate_integral = self._speed_error_integral
        if dt > 0:
            candidate_integral = float(np.clip(
                self._speed_error_integral + speed_error * dt,
                -self.max_speed_integral,
                self.max_speed_integral,
            ))
        unconstrained_nps = feedforward + self.speed_kp * speed_error + self.speed_ki * candidate_integral
        nps = float(np.clip(unconstrained_nps, self.propeller_rps_min, self.propeller_rps_max))
        # Conditional integration avoids wind-up when the actuator is saturated.
        if dt > 0 and nps == unconstrained_nps:
            self._speed_error_integral = candidate_integral
        return np.asarray([rudder, nps], dtype=float)

    def as_colav_controller(self) -> Any:
        """Return an IController subclass for COLAV Simulator."""
        try:
            from colav_simulator.core.controllers import IController
        except ImportError as exc:
            raise RuntimeError(
                "Install on Python 3.11 with `uv sync --extra colav` (upstream requires Python <3.12)."
            ) from exc

        class _ColavController(PymaneuveringColavController, IController):
            pass

        return _ColavController(
            self.backend,
            rudder_limit_rad=self.rudder_limit_rad,
            propeller_rps_min=self.propeller_rps_min,
            propeller_rps_max=self.propeller_rps_max,
            heading_kp=self.heading_kp,
            yaw_rate_kd=self.yaw_rate_kd,
            speed_kp=self.speed_kp,
            speed_ki=self.speed_ki,
            max_speed_integral=self.max_speed_integral,
        )
