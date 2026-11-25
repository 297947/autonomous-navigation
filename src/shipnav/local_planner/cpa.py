from collections.abc import Sequence
from math import hypot

from shipnav.schemas.navigation import CPAResult


def calculate_cpa(
    own_position_m: Sequence[float],
    own_velocity_mps: Sequence[float],
    target_position_m: Sequence[float],
    target_velocity_mps: Sequence[float],
) -> CPAResult:
    """Calculate TCPA and DCPA for constant relative velocity in a shared 2D metric frame.

    Position tuples are (x_east_m, y_north_m); velocity tuples are (vx_mps, vy_mps).
    If relative velocity is effectively zero, TCPA is defined as 0 and DCPA is current range.
    This is a kinematic screening calculation, not a complete collision-risk assessment.
    """
    if not all(len(values) == 2 for values in (
        own_position_m, own_velocity_mps, target_position_m, target_velocity_mps
    )):
        raise ValueError("all position and velocity inputs must have exactly two components")

    rx = float(target_position_m[0]) - float(own_position_m[0])
    ry = float(target_position_m[1]) - float(own_position_m[1])
    vx = float(target_velocity_mps[0]) - float(own_velocity_mps[0])
    vy = float(target_velocity_mps[1]) - float(own_velocity_mps[1])

    relative_speed_sq = vx * vx + vy * vy
    relative_speed = hypot(vx, vy)

    if relative_speed_sq <= 1e-12:
        tcpa = 0.0
    else:
        tcpa = -(rx * vx + ry * vy) / relative_speed_sq

    dcpa = hypot(rx + vx * tcpa, ry + vy * tcpa)
    return CPAResult(
        tcpa_s=tcpa,
        dcpa_m=dcpa,
        relative_speed_mps=relative_speed,
    )
