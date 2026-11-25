"""Optional factory for the upstream RLMPC TrajectoryTrackingMPC ICOLAV planner."""

from __future__ import annotations

from pathlib import Path
from typing import Any


def create_rlmpc_colav_baseline(config_file: Path | None = None) -> Any:
    """Instantiate the upstream TrajectoryTrackingMPC class.

    The upstream class directly subclasses COLAV Simulator's ICOLAV interface.
    It requires the RLMPC and COLAV dependencies, Acados, a compatible ENC,
    and the upstream scenario/configuration files. This factory does not hide
    those requirements or claim that a baseline can run without them.
    """
    try:
        from rlmpc.trajectory_tracking_mpc import TrajectoryTrackingMPC
    except ImportError as exc:
        raise RuntimeError(
            "RLMPC is an isolated upstream project. Clone it and run its install_project.sh "
            "in a dedicated Python 3.11 environment before using this baseline."
        ) from exc

    if config_file is None:
        return TrajectoryTrackingMPC()
    return TrajectoryTrackingMPC(config_file=config_file)
