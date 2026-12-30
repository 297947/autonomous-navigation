"""Primal warm starts for one-second, move-blocked MMG shooting."""

from dataclasses import dataclass
from math import tau

import numpy as np

from shipnav.local_planner.trajectory_planner import Actuators, RolloutPoint
from shipnav.ship_model.servo_mmg import numeric_step


@dataclass(frozen=True)
class PreviousPreview:
    target_id: str
    expected: RolloutPoint
    shifted: tuple[Actuators, ...]

    @classmethod
    def after(cls, target_id, points, commands, prefix):
        if (
            type(prefix) is not int
            or not 1 <= prefix <= 12
            or len(points) != 101
            or len(commands) != 100
        ):
            raise ValueError("invalid verified preview length")
        return cls(target_id, points[prefix], commands[prefix:] + (commands[-1],) * prefix)

    def matches(self, a, target_id):
        return (
            self.target_id == target_id
            and self.expected.time_s == a.now_s
            and self.expected.state == a.initial
            and self.expected.actuators == a.current
        )


def shooting_guess(a, model, response, commands, indices):
    """Re-integrate from measured state after changing the move grid."""
    if len(commands) != len(indices) or len(indices) != 100:
        raise ValueError("invalid warm start length")
    actual = np.array([a.current.rudder_rad, a.current.shaft_rps])
    peak = response.peak_change(a.limits) * (1 - 1e-9)
    state = a.initial
    states = []
    moves = []
    heading = state.heading_rad
    for i in range(len(indices) + 1):
        heading += (state.heading_rad - heading + tau / 2) % tau - tau / 2
        states.append(
            [
                state.x_m,
                state.y_m,
                heading,
                state.surge_mps,
                state.sway_mps,
                state.yaw_rate_radps,
                *actual,
            ]
        )
        if i == len(indices):
            break
        if i == 0 or indices[i] != indices[i - 1]:
            desired = np.array([commands[i].rudder_rad, commands[i].shaft_rps])
            cmd = np.clip(desired, actual - peak, actual + peak)
            moves.append(cmd)
        state, actual = numeric_step(model, state, actual, cmd, response, a.limits)
    return np.array(states).T, np.array(moves).T


def schedule(reserve, radius, previous):
    """Synthetic thresholds relative to own hull radius, at most two solves."""
    if not (0 <= reserve < float("inf") and 0 < radius < float("inf")):
        raise ValueError("invalid adaptive reserve")
    if previous or reserve < radius:
        return (4, 2)
    return (8, 4)
