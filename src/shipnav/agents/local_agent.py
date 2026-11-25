from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np

from shipnav.schemas.coordination import WorkflowState
from shipnav.ship_model.frames import enu_heading_to_ne


class LocalAvoidanceAgent:
    """Invoke an ICOLAV-compatible local planner using the selected global route.

    The result is stored as a candidate plan. It is not labelled safe unless an
    independent deterministic `result_evaluator` is supplied.
    """

    def __init__(
        self,
        planner: Any | None = None,
        result_evaluator: Callable[[np.ndarray, WorkflowState], dict[str, Any]] | None = None,
    ):
        self.planner = planner
        self.result_evaluator = result_evaluator

    def __call__(self, state: WorkflowState) -> WorkflowState:
        if self.planner is None:
            return {"errors": ["No COLAV-compatible planner is configured for the local agent."]}
        if "ship_state" not in state or "selected_route" not in state:
            return {"errors": ["Local planner requires ship_state and selected_route."]}

        route = state["selected_route"]
        ship = state["ship_state"]
        if len(route.waypoints) < 2:
            return {"errors": ["Selected global route must contain at least two waypoints."]}

        context = state.get("colav_context", {})
        speed_profile = route.reference_speeds_mps
        if not speed_profile:
            default_speed = state.get("default_reference_speed_mps")
            if default_speed is None or default_speed <= 0:
                return {
                    "errors": [
                        "Local planner requires a route speed profile or positive default_reference_speed_mps."
                    ]
                }
            speed_profile = [float(default_speed)] * len(route.waypoints)
        if len(speed_profile) != len(route.waypoints):
            return {"errors": ["Reference speed profile must contain one speed per waypoint."]}

        # COLAV Simulator's ICOLAV interface uses North-East coordinate order.
        waypoints_ne = np.asarray(
            [[point.y_m for point in route.waypoints],
             [point.x_m for point in route.waypoints]],
            dtype=float,
        )
        ownship_state_ne = np.asarray(
            [
                ship.y_m,
                ship.x_m,
                enu_heading_to_ne(ship.heading_rad),
                ship.surge_mps,
                -ship.sway_mps,
                -ship.yaw_rate_radps,
            ],
            dtype=float,
        )
        do_list = context.get("do_list", [])
        if not isinstance(do_list, list):
            return {"errors": ["colav_context.do_list must be a list."]}

        extra_kwargs = context.get("kwargs", {})
        if not isinstance(extra_kwargs, dict):
            return {"errors": ["colav_context.kwargs must be a dictionary."]}
        reserved = {"t", "waypoints", "speed_plan", "ownship_state", "do_list", "enc", "goal_state", "w"}
        conflicts = reserved.intersection(extra_kwargs)
        if conflicts:
            return {"errors": [f"colav_context.kwargs contains reserved keys: {sorted(conflicts)}"]}

        try:
            plan = self.planner.plan(
                t=float(context.get("t", 0.0)),
                waypoints=waypoints_ne,
                speed_plan=np.asarray(speed_profile, dtype=float),
                ownship_state=ownship_state_ne,
                do_list=do_list,
                enc=context.get("enc"),
                goal_state=context.get("goal_state"),
                w=context.get("disturbance"),
                **extra_kwargs,
            )
        except Exception as exc:  # Upstream planners can raise solver/ENC exceptions.
            return {"errors": [f"Local COLAV planner failed: {type(exc).__name__}: {exc}"]}

        plan_array = np.asarray(plan, dtype=float)
        if plan_array.ndim != 2 or plan_array.shape[0] != 9 or plan_array.shape[1] < 1:
            return {
                "errors": [
                    f"ICOLAV planner must return a 9xN plan (N>=1); received {plan_array.shape}."
                ]
            }

        result: WorkflowState = {
            "local_iteration": state.get("local_iteration", 0) + 1,
            "local_colav_plan": plan_array,
            "local_plan_status": "candidate_unverified",
            "feedback": (
                "Local planner returned a 9xN candidate plan. It has not been accepted as safe "
                "because no independent deterministic trajectory validator is configured."
            ),
            "errors": [],
        }
        if self.result_evaluator is not None:
            evaluation = self.result_evaluator(plan_array, state)
            if not isinstance(evaluation, dict):
                return {"errors": ["result_evaluator must return a dictionary."]}
            result.update(evaluation)
            result["local_plan_status"] = "evaluated"
        return result
