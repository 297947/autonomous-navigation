"""Run the M1102 model-scale manoeuvring benchmark against thesis Table 36."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.nelton_m1102_reference import (
    M1102RudderActuator,
    NeltonM1102ReferenceModel,
)


def initial_state() -> ShipState:
    return ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=1.646,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )


def _unwrap_heading(current: float, previous: float, unwrapped: float) -> float:
    delta = math.atan2(math.sin(current - previous), math.cos(current - previous))
    return unwrapped + delta


def _interpolate_crossing(
    previous_value: float,
    current_value: float,
    target_value: float,
    previous_position: tuple[float, float],
    current_position: tuple[float, float],
) -> tuple[float, float]:
    denominator = current_value - previous_value
    fraction = 1.0 if abs(denominator) < 1e-12 else (
        (target_value - previous_value) / denominator
    )
    fraction = max(0.0, min(1.0, fraction))
    return (
        previous_position[0]
        + fraction * (current_position[0] - previous_position[0]),
        previous_position[1]
        + fraction * (current_position[1] - previous_position[1]),
    )


def simulate_turning_circle(
    model: NeltonM1102ReferenceModel,
    direction: str,
    dt_s: float,
    duration_s: float,
) -> dict[str, Any]:
    """Simulate one 35-degree turn; direction is 'starboard' or 'port'."""
    if direction not in ("starboard", "port"):
        raise ValueError("direction must be 'starboard' or 'port'")
    sign = -1.0 if direction == "starboard" else 1.0
    state = initial_state()
    actuator = M1102RudderActuator()
    commanded = sign * math.radians(35.0)
    previous_heading = state.heading_rad
    unwrapped_heading = 0.0
    previous_directed_heading = 0.0
    previous_position = (state.x_m, state.y_m)
    advance = None
    tactical_diameter = None
    yaw_rates: list[float] = []
    speeds: list[float] = []
    positions: list[tuple[float, float]] = []

    steps = int(round(duration_s / dt_s))
    for index in range(steps):
        actual_rudder = actuator.step(commanded, dt_s)
        state = model.step(state, actual_rudder, 9.3, dt_s)
        unwrapped_heading = _unwrap_heading(
            state.heading_rad,
            previous_heading,
            unwrapped_heading,
        )
        previous_heading = state.heading_rad
        directed_heading = sign * unwrapped_heading
        position = (state.x_m, state.y_m)

        if (
            advance is None
            and previous_directed_heading < math.pi / 2.0
            and directed_heading >= math.pi / 2.0
        ):
            crossing = _interpolate_crossing(
                previous_directed_heading,
                directed_heading,
                math.pi / 2.0,
                previous_position,
                position,
            )
            advance = crossing[0]

        if (
            tactical_diameter is None
            and previous_directed_heading < math.pi
            and directed_heading >= math.pi
        ):
            crossing = _interpolate_crossing(
                previous_directed_heading,
                directed_heading,
                math.pi,
                previous_position,
                position,
            )
            tactical_diameter = abs(crossing[1])

        yaw_rates.append(abs(math.degrees(state.yaw_rate_radps)))
        speeds.append(math.hypot(state.surge_mps, state.sway_mps))
        positions.append(position)
        previous_directed_heading = directed_heading
        previous_position = position

    tail_count = max(1, min(len(speeds), int(round(10.0 / dt_s))))
    steady_speed = sum(speeds[-tail_count:]) / tail_count
    steady_yaw_rate = sum(yaw_rates[-tail_count:]) / tail_count
    steady_diameter_values = [
        2.0 * speed / math.radians(yaw_rate)
        for speed, yaw_rate in zip(
            speeds[-tail_count:],
            yaw_rates[-tail_count:],
        )
        if yaw_rate > 1e-6
    ]
    steady_diameter = (
        sum(steady_diameter_values) / len(steady_diameter_values)
        if steady_diameter_values
        else None
    )

    return {
        "direction": direction,
        "rudder_deg": 35.0,
        "advance_over_Lpp": (
            advance / model.lpp_m if advance is not None else None
        ),
        "tactical_diameter_over_Lpp": (
            tactical_diameter / model.lpp_m
            if tactical_diameter is not None
            else None
        ),
        "max_yaw_rate_deg_s": max(yaw_rates, default=0.0),
        "steady_yaw_rate_deg_s": steady_yaw_rate,
        "steady_speed_over_initial": steady_speed / 1.646,
        "steady_diameter_over_Lpp": (
            steady_diameter / model.lpp_m
            if steady_diameter is not None
            else None
        ),
        "final_heading_unwrapped_deg": math.degrees(unwrapped_heading),
        "final_speed_mps": speeds[-1] if speeds else None,
    }


def simulate_zigzag(
    model: NeltonM1102ReferenceModel,
    rudder_deg: float,
    first_direction: str,
    dt_s: float,
    duration_s: float,
) -> dict[str, Any]:
    """Simulate a standard +/- rudder, +/- heading zig-zag manoeuvre."""
    if first_direction not in ("starboard", "port"):
        raise ValueError("first_direction must be 'starboard' or 'port'")
    direction = -1.0 if first_direction == "starboard" else 1.0
    rudder_limit = math.radians(rudder_deg)
    state = initial_state()
    actuator = M1102RudderActuator()
    commanded = direction * rudder_limit
    previous_heading = state.heading_rad
    unwrapped_heading = 0.0
    reversal_count = 0
    t_a_prime = None
    first_overshoot = None
    second_overshoot = None
    first_peak = 0.0
    second_peak = 0.0
    previous_directed_heading = 0.0
    previous_directed_yaw = 0.0
    dt_steps = int(round(duration_s / dt_s))

    for index in range(dt_steps):
        actual_rudder = actuator.step(commanded, dt_s)
        state = model.step(state, actual_rudder, 9.3, dt_s)
        unwrapped_heading = _unwrap_heading(
            state.heading_rad,
            previous_heading,
            unwrapped_heading,
        )
        previous_heading = state.heading_rad
        time_s = (index + 1) * dt_s
        directed_heading = direction * unwrapped_heading
        directed_yaw = direction * state.yaw_rate_radps

        if reversal_count == 0 and directed_heading >= rudder_limit:
            t_a_prime = time_s * 1.646 / model.lpp_m
            commanded = -direction * rudder_limit
            reversal_count = 1
        elif reversal_count == 1:
            first_peak = max(first_peak, directed_heading)
            if (
                previous_directed_yaw > 0.0
                and directed_yaw <= 0.0
                and first_peak > rudder_limit
            ):
                first_overshoot = math.degrees(first_peak)
            if directed_heading <= -rudder_limit:
                commanded = direction * rudder_limit
                reversal_count = 2
        elif reversal_count == 2:
            second_peak = max(second_peak, -directed_heading)
            if (
                previous_directed_yaw < 0.0
                and directed_yaw >= 0.0
                and second_peak > rudder_limit
            ):
                second_overshoot = math.degrees(second_peak)
                break
        else:
            break

        previous_directed_heading = directed_heading
        previous_directed_yaw = directed_yaw

    return {
        "rudder_deg": rudder_deg,
        "heading_deg": rudder_deg,
        "first_direction": first_direction,
        "t_A_prime": t_a_prime,
        "first_overshoot_deg": first_overshoot,
        "second_overshoot_deg": second_overshoot,
        "completed_reversals": reversal_count,
    }


def run_validation(dt_s: float, turning_duration_s: float, zigzag_duration_s: float):
    reports = {}
    for sign_mode in ("physical_drag", "literal_equation"):
        model = NeltonM1102ReferenceModel(resistance_sign_mode=sign_mode)
        reports[sign_mode] = {
            "turning_35_starboard": simulate_turning_circle(
                model, "starboard", dt_s, turning_duration_s
            ),
            "turning_35_port": simulate_turning_circle(
                model, "port", dt_s, turning_duration_s
            ),
            "zigzag_10_10_first_starboard": simulate_zigzag(
                model, 10.0, "starboard", dt_s, zigzag_duration_s
            ),
            "zigzag_10_10_first_port": simulate_zigzag(
                model, 10.0, "port", dt_s, zigzag_duration_s
            ),
            "zigzag_20_20_first_starboard": simulate_zigzag(
                model, 20.0, "starboard", dt_s, zigzag_duration_s
            ),
            "zigzag_20_20_first_port": simulate_zigzag(
                model, 20.0, "port", dt_s, zigzag_duration_s
            ),
        }
    return {
        "reference": "Kołodziej 2024 PhD thesis, M1102, Tables 35-36",
        "dt_s": dt_s,
        "turning_duration_s": turning_duration_s,
        "zigzag_duration_s": zigzag_duration_s,
        "resistance_sign_branches": reports,
        "interpretation": (
            "Compare both sign branches against thesis Table 36. The report is a "
            "model-scale literature reproduction experiment, not target-vessel validation."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dt-s", type=float, default=0.01)
    parser.add_argument("--turning-duration-s", type=float, default=100.0)
    parser.add_argument("--zigzag-duration-s", type=float, default=80.0)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    if args.dt_s <= 0.0 or args.turning_duration_s <= 0.0 or args.zigzag_duration_s <= 0.0:
        parser.error("time step and simulation durations must be positive")

    report = run_validation(
        args.dt_s,
        args.turning_duration_s,
        args.zigzag_duration_s,
    )
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
