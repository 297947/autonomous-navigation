"""Adapter from project MPCPlanner to COLAV Simulator's ICOLAV contract."""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import numpy as np

from shipnav.schemas.environment import EnvironmentState
from shipnav.schemas.navigation import ShipState, TargetShipState, Waypoint2D
from shipnav.ship_model.frames import colav_state_to_enu, enu_heading_to_ne
from shipnav.simulation.disturbances import colav_disturbance_to_environment_state


class ColavPlannerAdapter:
    """Expose an injected project MPC planner through COLAV Simulator's ICOLAV API.

    Expected COLAV input conventions:
    - ownship_state: [North, East, psi_NE, u, v_starboard, r_clockwise]
    - waypoints: 2xN array in [North, East] order
    - do_list item: (id, [North, East, V_North, V_East], covariance, length, width)

    Returned trajectory is a 9xN array:
    [N, E, psi_NE, u, v_starboard, r_clockwise, u_dot, v_dot, r_dot].
    """

    def __init__(self, planner: Any, horizon_s: float, time_step_s: float):
        if not callable(getattr(planner, "solve", None)):
            raise TypeError("planner must expose solve(own_state, path, targets, horizon, dt).")
        if horizon_s <= 0 or time_step_s <= 0:
            raise ValueError("horizon_s and time_step_s must be positive.")
        self.planner = planner
        self.horizon_s = float(horizon_s)
        self.time_step_s = float(time_step_s)
        self._current_plan = np.zeros((9, 1), dtype=float)
        self._colav_data: dict[str, Any] = {}

    def reset(self) -> None:
        self._current_plan = np.zeros((9, 1), dtype=float)
        self._colav_data = {}
        reset = getattr(self.planner, "reset", None)
        if callable(reset):
            reset()

    def plan(
        self,
        t: float,
        waypoints: np.ndarray,
        speed_plan: np.ndarray,
        ownship_state: np.ndarray,
        do_list: list[tuple[int, np.ndarray, np.ndarray, float, float]],
        enc: Any = None,
        goal_state: np.ndarray | None = None,
        w: Any = None,
        **kwargs: Any,
    ) -> np.ndarray:
        del t, enc, goal_state, kwargs
        own = np.asarray(ownship_state, dtype=float).reshape(-1)
        if own.size != 6:
            raise ValueError("ownship_state must be [N,E,psi,u,v,r].")

        path_array = np.asarray(waypoints, dtype=float)
        if path_array.ndim != 2 or path_array.shape[0] != 2:
            raise ValueError("waypoints must be a 2xN array in [North, East] order.")
        reference_path = [
            Waypoint2D(x_m=float(path_array[1, i]), y_m=float(path_array[0, i]))
            for i in range(path_array.shape[1])
        ]
        own_enu = colav_state_to_enu(own)
        speeds = np.asarray(speed_plan, dtype=float).reshape(-1)
        if speeds.size not in (0, len(reference_path)):
            raise ValueError("speed_plan must be empty or have one speed per waypoint.")

        targets: list[TargetShipState] = []
        for item in do_list:
            if len(item) != 5:
                raise ValueError("Each dynamic obstacle must be (id,state,covariance,length,width).")
            target_id, target_state, covariance, length_m, beam_m = item
            target = np.asarray(target_state, dtype=float).reshape(-1)
            if target.size != 4:
                raise ValueError("Each target state must be [N,E,V_N,V_E].")
            north, east, v_north, v_east = map(float, target)
            targets.append(
                TargetShipState(
                    target_id=str(target_id),
                    x_m=east,
                    y_m=north,
                    velocity_x_mps=v_east,
                    velocity_y_mps=v_north,
                    length_m=float(length_m),
                    beam_m=float(beam_m),
                    covariance=(
                        np.asarray(covariance, dtype=float).tolist()
                        if covariance is not None else None
                    ),
                )
            )

        environment: EnvironmentState | None = colav_disturbance_to_environment_state(w)
        predicted: Sequence[ShipState] = self.planner.solve(
            own_enu,
            reference_path,
            speeds.tolist(),
            targets,
            self.horizon_s,
            self.time_step_s,
            environment=environment,
        )
        predicted = list(predicted)
        if not predicted:
            raise RuntimeError("MPC planner returned an empty trajectory.")

        output = np.zeros((9, len(predicted)), dtype=float)
        previous = np.asarray(
            [own[3], own[4], own[5]],
            dtype=float,
        )
        for index, state in enumerate(predicted):
            psi_ne = enu_heading_to_ne(state.heading_rad)
            body_ne = np.asarray(
                [state.surge_mps, -state.sway_mps, -state.yaw_rate_radps],
                dtype=float,
            )
            output[0:6, index] = [
                state.y_m,
                state.x_m,
                psi_ne,
                body_ne[0],
                body_ne[1],
                body_ne[2],
            ]
            output[6:9, index] = (body_ne - previous) / self.time_step_s
            previous = body_ne

        self._current_plan = output
        self._colav_data = {
            "predicted_trajectory_ne": output[0:3].copy(),
            "environment_enu": environment.model_dump() if environment is not None else None,
        }
        return output.copy()

    def get_current_plan(self) -> np.ndarray:
        return self._current_plan.copy()

    def get_colav_data(self) -> dict[str, Any]:
        return {
            key: value.copy() if isinstance(value, np.ndarray) else value
            for key, value in self._colav_data.items()
        }

    def plot_results(self, ax_map: Any, enc: Any, plt_handles: dict, **kwargs: Any) -> dict:
        """Plotting is delegated to the host simulator; keep its handle contract."""
        del ax_map, enc, kwargs
        return plt_handles

    def as_colav_planner(self) -> Any:
        """Return a real ICOLAV subclass if the optional COLAV package is installed."""
        try:
            from colav_simulator.core.colav.colav_interface import ICOLAV
        except ImportError as exc:
            raise RuntimeError(
                "Install on Python 3.11 with `uv sync --extra colav` (upstream requires Python <3.12)."
            ) from exc

        class _ColavPlanner(ColavPlannerAdapter, ICOLAV):
            pass

        return _ColavPlanner(
            planner=self.planner,
            horizon_s=self.horizon_s,
            time_step_s=self.time_step_s,
        )
