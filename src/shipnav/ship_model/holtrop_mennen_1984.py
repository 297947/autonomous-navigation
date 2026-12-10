"""Holtrop-Mennen (1984) calm-water resistance estimate for displacement hulls.

This is a preliminary deep-water resistance model. Unknown hull-form particulars
must be supplied as explicit scenarios; the function does not infer a bulb,
transom, appendage set or loading condition from principal dimensions alone.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, exp, isfinite, log10, sqrt
from typing import Any, Sequence


@dataclass(frozen=True)
class HoltropMennen1984Parameters:
    """Holtrop-Mennen inputs for one displacement/loading-condition scenario."""

    lpp_m: float
    breadth_m: float
    draft_m: float
    displacement_volume_m3: float
    block_coefficient: float
    midship_coefficient: float
    waterplane_area_coefficient: float
    lcb_percent_lwl: float = 0.0
    stern_shape_factor: float = 0.0
    bulb_transverse_area_m2: float = 0.0
    bulb_center_height_m: float = 0.0
    transom_area_m2: float = 0.0
    appendage_wetted_area_m2: float = 0.0
    appendage_form_factor: float = 1.5
    water_density_kg_m3: float = 1025.0
    kinematic_viscosity_m2_s: float = 1.19e-6
    forward_draft_m: float | None = None


@dataclass(frozen=True)
class HoltropMennen1984Result:
    """Dimensional calm-water resistance components at one ship speed."""

    speed_mps: float
    froude_number: float
    reynolds_number: float
    prismatic_coefficient: float
    wetted_surface_m2: float
    form_factor_1_plus_k1: float
    friction_coefficient_cf: float
    resistance_frictional_n: float
    resistance_viscous_hull_n: float
    resistance_appendage_n: float
    resistance_wave_n: float
    resistance_bulb_n: float
    resistance_transom_n: float
    resistance_correlation_n: float
    resistance_total_n: float
    effective_power_w: float


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _positive(value: Any, name: str) -> float:
    result = _finite(value, name)
    if result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def validate_holtrop_mennen_parameters(
    parameters: HoltropMennen1984Parameters,
) -> dict[str, float]:
    """Validate physical inputs and report empirical-method domain indicators."""
    length = _positive(parameters.lpp_m, "lpp_m")
    breadth = _positive(parameters.breadth_m, "breadth_m")
    draft = _positive(parameters.draft_m, "draft_m")
    volume = _positive(parameters.displacement_volume_m3, "displacement_volume_m3")
    cb = _finite(parameters.block_coefficient, "block_coefficient")
    cm = _finite(parameters.midship_coefficient, "midship_coefficient")
    cwp = _finite(
        parameters.waterplane_area_coefficient,
        "waterplane_area_coefficient",
    )
    lcb = _finite(parameters.lcb_percent_lwl, "lcb_percent_lwl")
    stern = _finite(parameters.stern_shape_factor, "stern_shape_factor")
    abt = _finite(parameters.bulb_transverse_area_m2, "bulb_transverse_area_m2")
    hb = _finite(parameters.bulb_center_height_m, "bulb_center_height_m")
    at = _finite(parameters.transom_area_m2, "transom_area_m2")
    sapp = _finite(parameters.appendage_wetted_area_m2, "appendage_wetted_area_m2")
    arf = _positive(parameters.appendage_form_factor, "appendage_form_factor")
    density = _positive(parameters.water_density_kg_m3, "water_density_kg_m3")
    viscosity = _positive(
        parameters.kinematic_viscosity_m2_s,
        "kinematic_viscosity_m2_s",
    )
    tf = draft if parameters.forward_draft_m is None else _positive(
        parameters.forward_draft_m,
        "forward_draft_m",
    )

    if not 0.0 < cb < 1.0:
        raise ValueError("block_coefficient must be in (0, 1)")
    if not cb <= cm <= 1.0:
        raise ValueError("midship_coefficient must be in [Cb, 1]")
    if not 0.0 < cwp < 1.0:
        raise ValueError("waterplane_area_coefficient must be in (0, 1)")
    if not -5.0 <= lcb <= 5.0:
        raise ValueError("lcb_percent_lwl must be in [-5, 5]")
    if not -10.0 <= stern <= 10.0:
        raise ValueError("stern_shape_factor must be in [-10, 10]")
    if min(abt, hb, at, sapp) < 0.0:
        raise ValueError("bulb, transom and appendage geometry must be non-negative")
    if abt == 0.0 and hb != 0.0:
        raise ValueError("bulb_center_height_m must be zero when bulb area is zero")
    if abt > 0.0 and hb > 0.6 * tf:
        raise ValueError("bulb centre height must not exceed 0.6 times forward draft")
    if tf <= 1.5 * hb and abt > 0.0:
        raise ValueError("forward draft must exceed 1.5 times bulb centre height")

    cp = cb / cm
    if not 0.55 <= cp <= 0.85:
        raise ValueError(
            f"Cp={cp:.4f} is outside the typical Holtrop-Mennen range [0.55, 0.85]"
        )
    l_over_b = length / breadth
    b_over_t = breadth / draft
    if not 3.9 <= l_over_b <= 15.0:
        raise ValueError(
            f"L/B={l_over_b:.4f} is outside the typical range [3.9, 15]"
        )
    if not 2.1 <= b_over_t <= 4.0:
        raise ValueError(
            f"B/T={b_over_t:.4f} is outside the typical range [2.1, 4.0]"
        )
    return {
        "L_over_B": l_over_b,
        "B_over_T": b_over_t,
        "C_P": cp,
        "forward_draft_m": tf,
        "water_density_kg_m3": density,
        "kinematic_viscosity_m2_s": viscosity,
    }


def holtrop_mennen_1984_form_factor(
    parameters: HoltropMennen1984Parameters,
) -> tuple[float, float]:
    """Return (1+k1, L_R) using the 1984 form-factor regression."""
    checked = validate_holtrop_mennen_parameters(parameters)
    length = parameters.lpp_m
    breadth = parameters.breadth_m
    draft = parameters.draft_m
    volume = parameters.displacement_volume_m3
    cp = checked["C_P"]
    lcb = parameters.lcb_percent_lwl
    l_run = length * (
        1.0 - cp + 0.06 * cp * lcb / (4.0 * cp - 1.0)
    )
    if l_run <= 0.0:
        raise ValueError("Holtrop-Mennen run length L_R must be positive")
    c14 = 1.0 + 0.011 * parameters.stern_shape_factor
    form_factor = (
        0.93
        + 0.487118
        * c14
        * (breadth / length) ** 1.06806
        * (draft / length) ** 0.46106
        * (length / l_run) ** 0.121563
        * (length**3 / volume) ** 0.36486
        * (1.0 - cp) ** -0.604247
    )
    if not isfinite(form_factor) or form_factor <= 0.0:
        raise ValueError("Holtrop-Mennen form factor is not finite and positive")
    return form_factor, l_run


def estimate_holtrop_mennen_1984(
    speed_mps: float,
    parameters: HoltropMennen1984Parameters,
) -> HoltropMennen1984Result:
    """Estimate calm-water deep-water resistance at one positive speed."""
    speed = _positive(speed_mps, "speed_mps")
    checked = validate_holtrop_mennen_parameters(parameters)
    length = parameters.lpp_m
    breadth = parameters.breadth_m
    draft = parameters.draft_m
    volume = parameters.displacement_volume_m3
    cb = parameters.block_coefficient
    cm = parameters.midship_coefficient
    cwp = parameters.waterplane_area_coefficient
    lcb = parameters.lcb_percent_lwl
    abt = parameters.bulb_transverse_area_m2
    hb = parameters.bulb_center_height_m
    at = parameters.transom_area_m2
    sapp = parameters.appendage_wetted_area_m2
    rho = checked["water_density_kg_m3"]
    nu = checked["kinematic_viscosity_m2_s"]
    tf = checked["forward_draft_m"]
    cp = checked["C_P"]

    froude = speed / sqrt(9.81 * length)
    if froude > 0.8:
        raise ValueError("Holtrop-Mennen 1984 is not used above Fn=0.8")
    reynolds = speed * length / nu
    if reynolds <= 1.0:
        raise ValueError("Reynolds number is too small for ITTC-1957 friction line")

    wetted_surface = (
        length
        * (2.0 * draft + breadth)
        * sqrt(cm)
        * (
            0.453
            + 0.4425 * cb
            - 0.2862 * cm
            - 0.003467 * breadth / draft
            + 0.3696 * cwp
        )
        + 2.38 * abt / cb
    )
    if wetted_surface <= 0.0:
        raise ValueError("estimated wetted surface is not positive")

    form_factor, l_run = holtrop_mennen_1984_form_factor(parameters)
    cf = 0.075 / (log10(reynolds) - 2.0) ** 2
    rf = 0.5 * rho * speed**2 * wetted_surface * cf
    rapp = 0.5 * rho * speed**2 * sapp * parameters.appendage_form_factor * cf

    ratio_bl = breadth / length
    if ratio_bl <= 0.11:
        c7 = 0.229577 * ratio_bl ** (1.0 / 3.0)
    elif ratio_bl <= 0.25:
        c7 = ratio_bl
    else:
        c7 = 0.5 - 0.0625 / ratio_bl

    if abt > 0.0:
        c3 = (
            0.56
            * abt**1.5
            / (breadth * draft * (0.31 * sqrt(abt) + tf - hb))
        )
        c2 = exp(-1.89 * sqrt(c3))
    else:
        c2 = 1.0

    c5 = 1.0 - 0.8 * at / (breadth * draft * cm)
    if length / breadth >= 12.0:
        wave_lambda = 1.446 * cp - 0.03 * length / breadth
    else:
        wave_lambda = 1.446 * cp - 0.36

    if cp <= 0.8:
        c16 = (
            8.07981 * cp
            - 13.8673 * cp**2
            + 6.984388 * cp**3
        )
    else:
        c16 = 1.73014 - 0.7067 * cp

    m1 = (
        0.0140407 * length / draft
        - 1.75254 * volume ** (1.0 / 3.0) / length
        - 4.79323 * breadth / length
        - c16
    )
    c15 = -1.69385
    m4 = 0.4 * c15 * exp(-0.034 / froude**3.29)
    c1 = (
        2223105.0
        * c7**3.78613
        * (draft / breadth) ** 1.07961
        * (90.0 - _entrance_angle_deg(parameters, cp, l_run)) ** -1.37565
    )
    c17 = (
        6919.3
        * cm**-1.3346
        * (volume / length**3) ** 2.00977
        * (length / breadth - 2.0) ** 1.40692
    )
    m3 = -7.2035 * (breadth / length) ** 0.326869 * (
        draft / breadth
    ) ** 0.605375

    wave_low = (
        c1
        * c2
        * c5
        * volume
        * rho
        * 9.81
        * exp(
            m1 * froude**-0.9
            + m4 * cos(wave_lambda / froude**2)
        )
    )
    wave_high = (
        c17
        * c2
        * c5
        * volume
        * rho
        * 9.81
        * exp(
            m3 * froude**-0.9
            + m4 * __import__("math").cos(wave_lambda / froude**2)
        )
    )
    if froude <= 0.4:
        rw = wave_low
    elif froude <= 0.55:
        rw = wave_low + (10.0 * froude - 4.0) * (
            wave_high - wave_low
        ) / 1.5
    else:
        rw = wave_high

    if abt > 0.0:
        pb = 0.56 * sqrt(abt) / (tf - 1.5 * hb)
        bulb_inflow_depth = tf - hb - 0.25 * sqrt(abt)
        if bulb_inflow_depth <= 0.0:
            raise ValueError("bulb geometry produces non-positive inflow depth")
        fni = speed / sqrt(
            9.81 * bulb_inflow_depth + 0.15 * speed**2
        )
        rb = (
            0.11
            * exp(-3.0 / pb**2)
            * fni**3
            * abt**1.5
            * rho
            * 9.81
            / (1.0 + fni**2)
        )
    else:
        rb = 0.0

    if at > 0.0:
        fn_transom = speed / sqrt(
            2.0 * 9.81 * at / (breadth * (1.0 + cwp))
        )
        c6 = 0.2 * (1.0 - 0.2 * fn_transom) if fn_transom < 5.0 else 0.0
        rtr = 0.5 * rho * speed**2 * at * c6
    else:
        rtr = 0.0

    c4 = min(tf / length, 0.04)
    ca = (
        0.006 * (length + 100.0) ** -0.16
        - 0.00205
        + 0.003
        * sqrt(length / 7.5)
        * cb**4
        * c2
        * (0.04 - c4)
    )
    ra = 0.5 * rho * speed**2 * wetted_surface * ca
    r_viscous = rf * form_factor
    total = r_viscous + rapp + rw + rb + rtr + ra
    if not isfinite(total) or total <= 0.0:
        raise ValueError("Holtrop-Mennen total resistance is not finite and positive")

    return HoltropMennen1984Result(
        speed_mps=speed,
        froude_number=froude,
        reynolds_number=reynolds,
        prismatic_coefficient=cp,
        wetted_surface_m2=wetted_surface,
        form_factor_1_plus_k1=form_factor,
        friction_coefficient_cf=cf,
        resistance_frictional_n=rf,
        resistance_viscous_hull_n=r_viscous,
        resistance_appendage_n=rapp,
        resistance_wave_n=rw,
        resistance_bulb_n=rb,
        resistance_transom_n=rtr,
        resistance_correlation_n=ra,
        resistance_total_n=total,
        effective_power_w=total * speed,
    )


def _entrance_angle_deg(
    parameters: HoltropMennen1984Parameters,
    cp: float,
    l_run: float,
) -> float:
    length = parameters.lpp_m
    breadth = parameters.breadth_m
    cwp = parameters.waterplane_area_coefficient
    lcb = parameters.lcb_percent_lwl
    volume = parameters.displacement_volume_m3
    exponent = (
        -(length / breadth) ** 0.80856
        * (1.0 - cwp) ** 0.30484
        * (1.0 - cp - 0.0225 * lcb) ** 0.6367
        * (l_run / breadth) ** 0.34574
        * (100.0 * volume / length**3) ** 0.16302
    )
    angle = 1.0 + 89.0 * exp(exponent)
    if not 0.0 < angle < 90.0:
        raise ValueError("Holtrop-Mennen entrance angle is outside (0, 90) degrees")
    return angle


def build_mmg_resistance_curve(
    speeds_mps: Sequence[float],
    parameters: HoltropMennen1984Parameters,
):
    """Convert dimensional Holtrop resistance into the MMG positive R0' curve."""
    from shipnav.ship_model.mmg_single_screw import ResistanceCoefficientCurve

    speeds = tuple(_positive(value, "speed_mps") for value in speeds_mps)
    if len(speeds) < 2 or any(
        right <= left for left, right in zip(speeds, speeds[1:])
    ):
        raise ValueError("speeds_mps must be strictly increasing with at least two points")
    results = [
        estimate_holtrop_mennen_1984(speed, parameters)
        for speed in speeds
    ]
    force_scale = tuple(
        0.5
        * parameters.water_density_kg_m3
        * parameters.lpp_m
        * parameters.draft_m
        * speed**2
        for speed in speeds
    )
    r0_prime = tuple(
        result.resistance_total_n / scale
        for result, scale in zip(results, force_scale)
    )
    curve = ResistanceCoefficientCurve(
        speed_mps=speeds,
        r0_prime=r0_prime,
    )
    curve.validate()
    return curve


def build_holtrop_mennen_resistance_envelope(
    speeds_mps: Sequence[float],
    parameter_scenarios: Sequence[HoltropMennen1984Parameters],
) -> dict[str, Any]:
    """Evaluate a transparent set of hull-form scenarios and summarize R(V)."""
    if not parameter_scenarios:
        raise ValueError("at least one Holtrop-Mennen parameter scenario is required")
    speeds = tuple(_positive(value, "speed_mps") for value in speeds_mps)
    if len(speeds) < 2 or any(
        right <= left for left, right in zip(speeds, speeds[1:])
    ):
        raise ValueError("speeds_mps must be strictly increasing")
    scenario_results = []
    for index, parameters in enumerate(parameter_scenarios):
        curve = [
            estimate_holtrop_mennen_1984(speed, parameters)
            for speed in speeds
        ]
        resistance_curve = []
        mmg_resistance_curve = []
        for result in curve:
            force_scale = (
                0.5
                * parameters.water_density_kg_m3
                * parameters.lpp_m
                * parameters.draft_m
                * result.speed_mps**2
            )
            r0_prime = result.resistance_total_n / force_scale
            resistance_curve.append(
                {
                    "speed_mps": result.speed_mps,
                    "froude_number": result.froude_number,
                    "resistance_total_n": result.resistance_total_n,
                    "effective_power_w": result.effective_power_w,
                    "components_n": {
                        "frictional": result.resistance_frictional_n,
                        "viscous_hull": result.resistance_viscous_hull_n,
                        "appendage": result.resistance_appendage_n,
                        "wave": result.resistance_wave_n,
                        "bulb": result.resistance_bulb_n,
                        "transom": result.resistance_transom_n,
                        "correlation": result.resistance_correlation_n,
                    },
                }
            )
            mmg_resistance_curve.append(
                {
                    "speed_mps": result.speed_mps,
                    "R0_prime": r0_prime,
                }
            )
        scenario_results.append(
            {
                "scenario_id": f"holtrop_1984_{index:03d}",
                "parameters": parameters.__dict__,
                "resistance_curve": resistance_curve,
                "mmg_resistance_curve": mmg_resistance_curve,
            }
        )
    summary = []
                    {
                        "speed_mps": result.speed_mps,
                        "froude_number": result.froude_number,
                        "resistance_total_n": result.resistance_total_n,
                        "effective_power_w": result.effective_power_w,
                        "components_n": {
                            "frictional": result.resistance_frictional_n,
                            "viscous_hull": result.resistance_viscous_hull_n,
                            "appendage": result.resistance_appendage_n,
                            "wave": result.resistance_wave_n,
                            "bulb": result.resistance_bulb_n,
                            "transom": result.resistance_transom_n,
                            "correlation": result.resistance_correlation_n,
                        },
                    }
                    for result in curve
                ],
            }
        )

    summary = []
    for index, speed in enumerate(speeds):
        resistance_values = [
            item["resistance_curve"][index]["resistance_total_n"]
            for item in scenario_results
        ]
        power_values = [
            item["resistance_curve"][index]["effective_power_w"]
            for item in scenario_results
        ]
        summary.append(
            {
                "speed_mps": speed,
                "resistance_total_n": {
                    "minimum": min(resistance_values),
                    "median": sorted(resistance_values)[len(resistance_values) // 2],
                    "maximum": max(resistance_values),
                },
                "effective_power_w": {
                    "minimum": min(power_values),
                    "median": sorted(power_values)[len(power_values) // 2],
                    "maximum": max(power_values),
                },
                "R0_prime": {
                    "minimum": min(
                        item["mmg_resistance_curve"][index]["R0_prime"]
                        for item in scenario_results
                    ),
                    "median": sorted(
                        item["mmg_resistance_curve"][index]["R0_prime"]
                        for item in scenario_results
                    )[len(scenario_results) // 2],
                    "maximum": max(
                        item["mmg_resistance_curve"][index]["R0_prime"]
                        for item in scenario_results
                    ),
                },
            }
        )
    return {
        "status": "preliminary_holtrop_mennen_1984_deep_water_resistance_envelope",
        "method": "Holtrop_Mennen_1984",
        "scenario_count": len(scenario_results),
        "speed_grid_mps": list(speeds),
        "summary_by_speed": summary,
        "scenarios": scenario_results,
        "limitations": [
            "Empirical calm-water deep-water method; not validated for shallow inland water or bank effects.",
            "The output depends on assumed Cp, Cm, Cwp, LCB, stern shape and bulb geometry.",
            "No appendage resistance is included unless appendage area is explicitly supplied.",
            "No target-specific towing-tank, CFD or sea-trial resistance data are available.",
            "The resulting resistance curve is a prior scenario, not a measured target resistance curve.",
        ],
    }
