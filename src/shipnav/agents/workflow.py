from collections.abc import Callable
from typing import Any

from shipnav.schemas.coordination import WorkflowState


def route_after_task(state: WorkflowState) -> str:
    return "global" if not state.get("errors") else "done"


def route_after_global(state: WorkflowState) -> str:
    return "local" if not state.get("errors") else "done"


def route_after_local(state: WorkflowState, max_local_iterations: int = 3) -> str:
    action = state.get("replanning_action")
    if action == "global_replan":
        return "global_replan"
    if action == "review_task_constraints":
        return "review_task"
    if action == "restore_original_route":
        return "done"
    if action in {"continue_local_avoidance", "adjust_return_trajectory"}:
        if state.get("local_iteration", 0) < max_local_iterations:
            return "local_adjustment"
    return "done"


def build_langgraph_workflow(
    nodes: dict[str, Callable[[WorkflowState], dict[str, Any]]],
    max_local_iterations: int = 3,
):
    """Build an optional LangGraph workflow from injected specialist nodes.

    Invalid task configurations and failed global searches terminate cleanly.
    Local iteration is bounded to prevent accidental infinite loops. The
    deterministic coordinator, not the LLM, owns the routing decision.
    """
    try:
        from langgraph.graph import END, StateGraph
    except ImportError as exc:
        raise RuntimeError(
            "LangGraph is optional. Install it with `uv sync --extra agents`."
        ) from exc

    required = ["task_agent", "global_agent", "local_agent"]
    missing = set(required) - set(nodes)
    if missing:
        raise ValueError(f"Missing workflow nodes: {sorted(missing)}")
    if max_local_iterations < 0:
        raise ValueError("max_local_iterations must be >= 0")

    graph = StateGraph(WorkflowState)
    for name in required:
        graph.add_node(name, nodes[name])

    graph.set_entry_point("task_agent")
    graph.add_conditional_edges(
        "task_agent",
        route_after_task,
        {"global": "global_agent", "done": END},
    )
    graph.add_conditional_edges(
        "global_agent",
        route_after_global,
        {"local": "local_agent", "done": END},
    )
    graph.add_conditional_edges(
        "local_agent",
        lambda state: route_after_local(state, max_local_iterations),
        {
            "global_replan": "global_agent",
            "review_task": "task_agent",
            "local_adjustment": "local_agent",
            "done": END,
        },
    )
    return graph.compile()
