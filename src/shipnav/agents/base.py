from typing import Protocol

from shipnav.schemas.coordination import WorkflowState


class AgentNode(Protocol):
    """Callable node contract compatible with a state-graph workflow."""

    def __call__(self, state: WorkflowState) -> WorkflowState:
        ...
