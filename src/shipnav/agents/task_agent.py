from typing import Any

from pydantic import ValidationError

from shipnav.schemas.coordination import WorkflowState
from shipnav.schemas.task import TaskConfig


class TaskUnderstandingAgent:
    """Task agent scaffold: validate structured tasks; LLM parsing is a later adapter."""

    def __call__(self, state: WorkflowState) -> WorkflowState:
        raw_task: Any = state.get("task")
        if isinstance(raw_task, TaskConfig):
            task = raw_task
        elif isinstance(raw_task, dict):
            try:
                task = TaskConfig.model_validate(raw_task)
            except ValidationError as exc:
                return {"errors": [f"Task validation failed: {exc}"]}
        else:
            return {"errors": ["Task agent requires a TaskConfig or task dictionary."]}

        return {"task": task, "task_version": task.version, "errors": []}
