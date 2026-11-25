from typing import Protocol

from shipnav.schemas.navigation import ShipState


class ShipDynamicsModel(Protocol):
    """Common project-level interface for a three-DOF ship dynamics backend."""

    def step(
        self,
        state: ShipState,
        rudder_angle_rad: float,
        propeller_rps: float,
        time_step_s: float,
        environment: object | None = None,
    ) -> ShipState:
        """Advance one step; project rudder angle is positive to port (CCW)."""
        ...
