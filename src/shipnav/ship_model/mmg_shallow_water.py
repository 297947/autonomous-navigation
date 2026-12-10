"""Published Millward shallow-water viscous resistance correction for MMG.

The correction follows the D_k term reproduced by Zhang et al. (2025),
Eq. (6), based on Millward (1989). It modifies only the hull viscous-resistance
term. It is not a complete shallow-water manoeuvring model and does not alter
hull derivatives, added masses, propeller/rudder interaction, squat or bank forces.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from math import isfinite
from typing import Any

from shipnav.ship_model.holtrop_mennen_1984 import (
    HoltropMennen1984Parameters,
    estimate_holtrop_mennen_1984,
)


VALIDATED_H_OVER_T_RANGE = (1.2, 19.3)


@dataclass(frozen=True)
class ShallowWaterResistancePoint:
    """Deep-water Holtrop resistance plus the incremental shallow-water term."""

    speed_mps: float
    h_over_t: float
    water_depth_m: float
    millward_dk: float
    deep_water_resistance_n: float
    frictional_resistance_n: float
    additional_shallow_resistance_n: float
    shallow_water_resistance_n: float
    deep_water_effective_power_w: float
    shallow_water_effective_power_w: float
    resistance_increase_percent: float
    r0_prime_deep_water: float
    r0_prime_shallow_water: float


def _positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def millward_additional_form_factor(h_over_t: float) -> float:
    """Return D_k = 0.644 (H/T)^(-1.72), within the cited validation range."""
    ratio = _positive(h_over_t, "h_over_t")
    lower, upper = VALIDATED_H_OVER_T_RANGE
    if not lower <= ratio <= upper:
        raise ValueError(
            f"h_over_t must be within the published validation range [{lower}, {upper}]"
        )
    return 0.644 * ratio**-1.72


def estimate_shallow_water_resistance(
    speed_mps: float,
    parameters: HoltropMennen1984Parameters,
    h_over_t: float,
) -> ShallowWaterResistancePoint:
    """Apply the Millward D_k increment to the Holtrop deep-water friction term.

    The increment is Delta R = R_F * D_k, where R_F is the ITTC-1957 frictional
    resistance returned by the deep-water Holtrop-Mennen calculation. All other
    deep-water components are retained unchanged. This is a resistance-only
    correction; do not interpret it as shallow-water MMG coefficient correction.
    """
    speed = _positive(speed_mps, "speed_mps")
    ratio = _positive(h_over_t, "h_over_t")
    dk = millward_additional_form_factor(ratio)
    base = estimate_holtrop_mennen_1984(speed, parameters)

    additional = base.resistance_frictional_n * dk
    corrected = base.resistance_total_n + additional
    force_scale = (
        0.5
        * parameters.water_density_kg_m3
        * parameters.lpp_m
        * parameters.draft_m
        * speed**2
    )
    if force_scale <= 0.0 or not isfinite(force_scale):
        raise ValueError("MMG force scale must be finite and positive")

    return ShallowWaterResistancePoint(
        speed_mps=speed,
        h_over_t=ratio,
        water_depth_m=ratio * parameters.draft_m,
        millward_dk=dk,
        deep_water_resistance_n=base.resistance_total_n,
        frictional_resistance_n=base.resistance_frictional_n,
        additional_shallow_resistance_n=additional,
        shallow_water_resistance_n=corrected,
        deep_water_effective_power_w=base.resistance_total_n * speed,
        shallow_water_effective_power_w=corrected * speed,
        resistance_increase_percent=(
            100.0 * additional / base.resistance_total_n
        ),
        r0_prime_deep_water=base.resistance_total_n / force_scale,
        r0_prime_shallow_water=corrected / force_scale,
    )


def build_mmg_shallow_water_resistance_curve(
    speeds_mps: Sequence[float],
    parameters: HoltropMennen1984Parameters,
    h_over_t: float,
):
    """Build a project MMG R0' curve with the published resistance-only correction."""
    from shipnav.ship_model.mmg_single_screw import ResistanceCoefficientCurve

    speeds = tuple(_positive(value, "speed_mps") for value in speeds_mps)
    if len(speeds) < 2 or any(
        right <= left for left, right in zip(speeds, speeds[1:])
    ):
        raise ValueError("speeds_mps must be strictly increasing with at least two points")
    points = [
        estimate_shallow_water_resistance(speed, parameters, h_over_t)
        for speed in speeds
    ]
    curve = ResistanceCoefficientCurve(
        speed_mps=speeds,
        r0_prime=tuple(point.r0_prime_shallow_water for point in points),
    )
    curve.validate()
    return curve


def build_shallow_water_resistance_envelope(
    speeds_mps: Sequence[float],
    parameters: HoltropMennen1984Parameters,
    h_over_t_values: Sequence[float],
) -> dict[str, Any]:
    """Build separate resistance-only curves across the published H/T cases."""
    if not h_over_t_values:
        raise ValueError("at least one H/T ratio is required")
    ratios = tuple(_positive(value, "h_over_t") for value in h_over_t_values)
    if len(set(ratios)) != len(ratios):
        raise ValueError("H/T ratios must be unique")
    speed_grid = tuple(_positive(value, "speed_mps") for value in speeds_mps)
    if len(speed_grid) < 2 or any(
        right <= left for left, right in zip(speed_grid, speed_grid[1:])
    ):
        raise ValueError("speeds_mps must be strictly increasing with at least two points")

    scenarios = []
    for ratio in ratios:
        points = [
            estimate_shallow_water_resistance(speed, parameters, ratio)
            for speed in speed_grid
        ]
        scenarios.append(
            {
                "h_over_t": ratio,
                "water_depth_m": ratio * parameters.draft_m,
                "millward_dk": millward_additional_form_factor(ratio),
                "resistance_curve": [
                    point.__dict__ for point in points
                ],
                "mmg_r0_prime_curve": [
                    {
                        "speed_mps": point.speed_mps,
                        "r0_prime": point.r0_prime_shallow_water,
                    }
                    for point in points
                ],
            }
        )

    return {
        "status": "published_shallow_water_resistance_only_sensitivity",
        "method": "Millward_1989_Dk_as_reproduced_by_Zhang_2025_Eq_6",
        "validated_h_over_t_range": list(VALIDATED_H_OVER_T_RANGE),
        "target_geometry": {
            "Lpp_m": parameters.lpp_m,
            "B_m": parameters.breadth_m,
            "draft_m": parameters.draft_m,
            "Cb": parameters.block_coefficient,
            "water_density_kg_m3": parameters.water_density_kg_m3,
        },
        "speed_grid_mps": list(speed_grid),
        "scenarios": scenarios,
        "limitations": [
            "Only the additional viscous-resistance term is corrected.",
            "Deep-water hull derivatives and added masses are unchanged.",
            (
                "Propeller wake, thrust deduction, rudder inflow and steering "
                "derivatives are unchanged."
            ),
            "Squat, trim, under-keel-clearance feedback and bank forces are not modelled.",
            (
                "The source validation uses a TPTR pusher-barge, not this "
                "provisional single-screw cargo design."
            ),
            "This is a resistance sensitivity prior, not target-vessel shallow-water validation.",
        ],
    }
