from collections.abc import Sequence
from typing import Protocol

from shipnav.schemas.environment import EnvironmentState
from shipnav.schemas.navigation import ShipState, TargetShipState, Waypoint2D


class MPCPlanner(Protocol):
    """Adapter contract for a selected MPC/NMPC implementation."""

    def solve(
        self,
        own_state: ShipState,
        reference_path: Sequence[Waypoint2D],
        reference_speeds_mps: Sequence[float],
        target_ships: Sequence[TargetShipState],
        horizon_s: float,
        time_step_s: float,
        environment: EnvironmentState | None = None,
    ) -> list[ShipState]:
        """Return a predicted state trajectory; implementation is provided by an adapter."""
        ...
