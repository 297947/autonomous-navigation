from dataclasses import dataclass
from typing import Protocol, Sequence

from shipnav.schemas.navigation import ShipState, TargetShipState


@dataclass
class SimulationSnapshot:
    time_s: float
    own_ship: ShipState
    target_ships: Sequence[TargetShipState]


class SimulationAdapter(Protocol):
    """Common interface for COLAV Simulator or another selected simulator."""

    def reset(self, scenario_id: str) -> SimulationSnapshot:
        ...

    def step(self, control: dict[str, float], time_step_s: float) -> SimulationSnapshot:
        ...

    def snapshot(self) -> SimulationSnapshot:
        ...
