from shipnav.schemas.coordination import WorkflowState


def validate_task_version(state: WorkflowState, expected_version: int) -> bool:
    """Reject stale planning outputs generated against an older task configuration."""
    return state.get("task_version") == expected_version
