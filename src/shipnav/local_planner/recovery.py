from dataclasses import dataclass

from shipnav.schemas.coordination import ReplanningAction


@dataclass(frozen=True)
class RecoveryAssessment:
    risk_cleared: bool
    return_trajectory_feasible: bool
    remaining_route_valid: bool
    task_constraints_satisfied: bool


def decide_replanning_action(assessment: RecoveryAssessment) -> ReplanningAction:
    """Deterministic recovery routing based on the four conditions in the proposal."""
    if not assessment.risk_cleared:
        return "continue_local_avoidance"
    if (
        assessment.return_trajectory_feasible
        and assessment.remaining_route_valid
        and assessment.task_constraints_satisfied
    ):
        return "restore_original_route"
    if not assessment.return_trajectory_feasible:
        return "adjust_return_trajectory"
    if not assessment.remaining_route_valid:
        return "global_replan"
    return "review_task_constraints"
