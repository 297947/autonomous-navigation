from typing import Any, Literal, TypedDict

from .navigation import PathCandidate, ShipState
from .task import TaskConfig

ReplanningAction = Literal[
    "continue_local_avoidance",
    "restore_original_route",
    "adjust_return_trajectory",
    "global_replan",
    "review_task_constraints",
]


class WorkflowState(TypedDict, total=False):
    """Shared state passed between the three specialist agents."""

    task: TaskConfig
    ship_state: ShipState
    start_node: Any
    goal_node: Any
    candidate_routes: list[PathCandidate]
    candidate_node_paths: list[list[Any]]
    selected_route: PathCandidate
    selected_node_path: list[Any]
    local_trajectory: list[tuple[float, float]]
    local_colav_plan: Any
    local_plan_status: str
    colav_context: dict[str, Any]
    default_reference_speed_mps: float
    replanning_action: ReplanningAction
    local_iteration: int
    feedback: str
    errors: list[str]
    task_version: int
    environment_snapshot: dict[str, Any]
    # Versioned P8 data crossing the optional LangGraph boundary.
    mission_json: str
    route_json: str
    review_json: str
