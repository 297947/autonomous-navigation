"""P5 constant-ground-velocity, finite-horizon multi-target nominal screening.

This offline research baseline is not a collision-safety or COLREGs decision
engine. It never treats missing/stale dimensions or observations as clear.
"""

from dataclasses import dataclass
from enum import StrEnum
from math import hypot, isfinite

from shipnav.local_planner.cpa import calculate_cpa
from shipnav.schemas.navigation import TargetShipState
from shipnav.schemas.vessel import HullEnvelope


class ScreenStatus(StrEnum):
    POTENTIAL_CONFLICT = "potential_conflict"
    NO_NOMINAL_CONFLICT = "no_nominal_conflict_in_window"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class TimedTarget:
    state: TargetShipState
    observed_at_s: float
    envelope: HullEnvelope | None = None


@dataclass(frozen=True)
class TargetScreen:
    target_id: str
    status: ScreenStatus
    reason: str
    age_s: float | None = None
    range_m: float | None = None
    raw_tcpa_s: float | None = None
    window_tcpa_s: float | None = None
    window_dcpa_m: float | None = None
    required_separation_m: float | None = None
    nominal_clearance_m: float | None = None


def _finite_pair(values, name: str) -> tuple[float, float]:
    if len(values) != 2 or not all(isfinite(value) for value in values):
        raise ValueError(f"{name} must contain two finite values")
    return float(values[0]), float(values[1])


def screen_traffic(
    *,
    own_position_m: tuple[float, float],
    own_ground_velocity_mps: tuple[float, float],
    own_envelope: HullEnvelope,
    targets: tuple[TimedTarget, ...],
    now_s: float,
    horizon_s: float,
    max_target_age_s: float,
    additional_clearance_m: float,
) -> tuple[TargetScreen, ...]:
    """Time-align observations and screen closest separation in [now, now+horizon].

    All positions/ground velocities must share ENU, metres and m/s; timestamps
    must share a clock. Do not pass body-frame through-water velocity directly.
    Envelopes are conservative enclosing circles, not hydrodynamic ship domains.
    Covariance, acceleration, current changes and traffic completeness are not
    evaluated: a no-nominal-conflict result does not imply safe passage.
    """
    ox, oy = _finite_pair(own_position_m, "own_position_m")
    ovx, ovy = _finite_pair(own_ground_velocity_mps, "own_ground_velocity_mps")
    if not all(isfinite(v) for v in (
        now_s, horizon_s, max_target_age_s, additional_clearance_m
    )):
        raise ValueError("screen configuration must be finite")
    if horizon_s <= 0 or max_target_age_s < 0 or additional_clearance_m < 0:
        raise ValueError("horizon must be positive; age and clearance must be nonnegative")
    ids = [target.state.target_id for target in targets]
    if any(not tid for tid in ids) or len(set(ids)) != len(ids):
        raise ValueError("target IDs must be nonempty and unique in each snapshot")

    reports = []
    for target in targets:
        s = target.state
        if not all(isfinite(v) for v in (
            target.observed_at_s, s.x_m, s.y_m, s.velocity_x_mps, s.velocity_y_mps
        )):
            reports.append(TargetScreen(s.target_id, ScreenStatus.UNKNOWN, "nonfinite_state"))
            continue
        age = now_s - target.observed_at_s
        if not 0 <= age <= max_target_age_s:
            reports.append(TargetScreen(
                s.target_id, ScreenStatus.UNKNOWN, "future_or_stale_observation", age_s=age
            ))
            continue
        tx = s.x_m + s.velocity_x_mps * age
        ty = s.y_m + s.velocity_y_mps * age
        rx, ry = tx - ox, ty - oy
        vx, vy = s.velocity_x_mps - ovx, s.velocity_y_mps - ovy
        cpa = calculate_cpa((ox, oy), (ovx, ovy), (tx, ty),
                            (s.velocity_x_mps, s.velocity_y_mps))
        t = min(horizon_s, max(0.0, cpa.tcpa_s))
        distance = hypot(rx + vx * t, ry + vy * t)
        common = dict(age_s=age, range_m=hypot(rx, ry), raw_tcpa_s=cpa.tcpa_s,
                      window_tcpa_s=t, window_dcpa_m=distance)
        if target.envelope is None:
            reports.append(TargetScreen(
                s.target_id, ScreenStatus.UNKNOWN, "missing_hull_envelope", **common
            ))
            continue
        # Where the producer also provides dimensions, refuse a contradictory
        # smaller hull envelope instead of silently evaluating it.
        if ((s.length_m is not None and s.length_m > target.envelope.length_overall_m)
                or (s.beam_m is not None and s.beam_m > target.envelope.maximum_beam_m)):
            reports.append(TargetScreen(
                s.target_id, ScreenStatus.UNKNOWN, "inconsistent_hull_envelope", **common
            ))
            continue
        required = (
            own_envelope.bounding_radius_m + target.envelope.bounding_radius_m
            + additional_clearance_m
        )
        clearance = distance - required
        conflict = clearance <= 0
        reports.append(TargetScreen(
            s.target_id,
            ScreenStatus.POTENTIAL_CONFLICT if conflict else ScreenStatus.NO_NOMINAL_CONFLICT,
            "nominal_envelope_overlap" if conflict else "nominal_envelope_separation",
            **common,
            required_separation_m=required,
            nominal_clearance_m=clearance,
        ))
    return tuple(reports)
