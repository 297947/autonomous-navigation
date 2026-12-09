"""Run explicit M1102 MMG convention branches against thesis Table 36.

The thesis contains a drift-angle sign ambiguity between Eq. (32) and Fig. 13,
and an R0 sign ambiguity between Table 35 and Eq. (29). The rudder-rate value is
reported in Table 1, but the manoeuvring-prediction section does not explicitly
state whether the numerical rudder command is rate-limited. This runner evaluates
ideal-step, 2.32 deg/s and 11.6 deg/s inputs instead of silently choosing one.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.nelton_m1102_reference import (
    M1102RudderActuator,
    NeltonM1102ReferenceModel,
)

U0_MPS = 1.646
N_P_RPS = 9.3
RUDDER_MODES = ("ideal_step", "rate_2p32", "rate_11p6")
DRIFT_MODES = ("printed_eq32", "figure13_consistent")
RESISTANCE_MODES = ("physical_drag", "literal_equation")

TABLE36 = {
    "turning_35_starboard": {
        "advance_over_Lpp": 2.71,
        "tactical_diameter_over_Lpp": 2.61,
        "max_yaw_rate_deg_s": 9.20,
        "steady_yaw_rate_deg_s": 4.66,
        "steady_speed_over_initial": 0.31,
        "steady_diameter_over_Lpp": 2.06,
    },
    "turning_35_port": {
        "advance_over_Lpp": 2.76,
        "tactical_diameter_over_Lpp": 2.69,
        "max_yaw_rate_deg_s": 8.95,
        "steady_yaw_rate_deg_s": 4.60,
        "steady_speed_over_initial": 0.32,
        "steady_diameter_over_Lpp": 2.14,
    },
    "zigzag_10_10_starboard": {
        "t_A_prime": 1.34,
        "first_overshoot_deg": 13.8,
        "second_overshoot_deg": 17.3,
    },
    "zigzag_10_10_port": {
        "t_A_prime": 1.37,
        "first_overshoot_deg": 11.7,
        "second_overshoot_deg": 20.7,
    },
    "zigzag_20_20_starboard": {
        "t_A_prime": 1.50,
        "first_overshoot_deg": 23.5,
        "second_overshoot_deg": 14.4,
    },
    "zigzag_20_20_port": {
        "t_A_prime": 1.53,
        "first_overshoot_deg": 21.6,
        "second_overshoot_deg": 15.7,
    },
}


def initial_state() -> ShipState:
    """Start on the ENU +East axis; manoeuvre metrics are relative to this course."""
    return ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=U0_MPS,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )


def _unwrap_heading(current: float, previous: float, unwrapped: float) -> float:
    delta = math.atan2(math.sin(current - previous), math.cos(current - previous))
    return unwrapped + delta


def _rudder_rate_for_mode(mode: str) -> float | None:
    if mode == "ideal_step":
        return None
    if mode == "rate_2p32":
        return 2.32
    if mode == "rate_11p6":
        return 11.6
    raise ValueError(f"unknown rudder mode: {mode}")


def _rudder_input(
    commanded_rad: float,
    dt_s: float,
    actuator: M1102RudderActuator | None,
) -> float:
    return commanded_rad if actuator is None else actuator.step(commanded_rad, dt_s)


def _valid_state(state: ShipState) -> bool:
    values = (
        state.x_m,
        state.y_m,
        state.heading_rad,
        state.surge_mps,
        state.sway_mps,
        state.yaw_rate_radps,
    )
    return all(math.isfinite(value) for value in values) and max(
        abs(value) for value in values
    ) < 1.0e4


def simulate_turning_circle(
    model: NeltonM1102ReferenceModel,
    direction: str,
    dt_s: float,
    duration_s: float,
    rudder_mode: str,
) -> dict[str, object]:
    """Simulate one 35-degree turn; direction is 'starboard' or 'port'."""
    if direction not in ("starboard", "port"):
        raise ValueError("direction must be 'starboard' or 'port'")
    sign = -1.0 if direction == "starboard" else 1.0
    state = initial_state()
    rudder_rate = _rudder_rate_for_mode(rudder_mode)
    actuator = (
        M1102RudderActuator(max_rate_deg_s=rudder_rate)
        if rudder_rate is not None
        else None
    )
    commanded = sign * math.radians(35.0)
    previous_heading = state.heading_rad
    unwrapped_heading = 0.0
    previous_directed_heading = 0.0
    previous_position = (state.x_m, state.y_m)
    advance = None
    tactical_diameter = None
    yaw_rates: list[float] = []
    speeds: list[float] = []
    steps = int(round(duration_s / dt_s))

    for index in range(steps):
        actual_rudder = _rudder_input(commanded, dt_s, actuator)
        try:
            state = model.step(state, actual_rudder, N_P_RPS, dt_s)
        except (ArithmeticError, FloatingPointError, OverflowError) as exc:
            return {
                "status": "diverged",
                "time_s": (index + 1) * dt_s,
                "reason": str(exc),
                "last_state": state.model_dump(),
            }
        if not _valid_state(state):
            return {
                "status": "diverged",
                "time_s": (index + 1) * dt_s,
                "reason": "non-finite or unbounded state",
                "last_state": state.model_dump(),
            }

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
            fraction = (
                (math.pi / 2.0 - previous_directed_heading)
                / (directed_heading - previous_directed_heading)
            )
            advance = previous_position[0] + fraction * (
                position[0] - previous_position[0]
            )

        if (
            tactical_diameter is None
            and previous_directed_heading < math.pi
            and directed_heading >= math.pi
        ):
            fraction = (
                (math.pi - previous_directed_heading)
                / (directed_heading - previous_directed_heading)
            )
            tactical_diameter = abs(
                previous_position[1]
                + fraction * (position[1] - previous_position[1])
            )

        yaw_rates.append(abs(math.degrees(state.yaw_rate_radps)))
        speeds.append(math.hypot(state.surge_mps, state.sway_mps))
        previous_directed_heading = directed_heading
        previous_position = position

    tail_count = max(1, min(len(speeds), int(round(10.0 / dt_s))))
    steady_speed = sum(speeds[-tail_count:]) / tail_count
    steady_yaw_rate = sum(yaw_rates[-tail_count:]) / tail_count
    steady_diameter_values = [
        2.0 * speed / math.radians(yaw_rate)
        for speed, yaw_rate in zip(speeds[-tail_count:], yaw_rates[-tail_count:])
        if yaw_rate > 1e-6
    ]
    steady_diameter = (
        sum(steady_diameter_values) / len(steady_diameter_values)
        if steady_diameter_values
        else None
    )
    return {
        "status": "completed",
        "rudder_mode": rudder_mode,
        "rudder_rate_deg_s": rudder_rate,
        "direction": direction,
        "advance_over_Lpp": advance / model.lpp_m if advance is not None else None,
        "tactical_diameter_over_Lpp": (
            tactical_diameter / model.lpp_m if tactical_diameter is not None else None
        ),
        "max_yaw_rate_deg_s": max(yaw_rates, default=0.0),
        "steady_yaw_rate_deg_s": steady_yaw_rate,
        "steady_speed_over_initial": steady_speed / U0_MPS,
        "steady_diameter_over_Lpp": (
            steady_diameter / model.lpp_m if steady_diameter is not None else None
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
    rudder_mode: str,
) -> dict[str, object]:
    """Simulate a standard +/- rudder, +/- heading zig-zag manoeuvre."""
    if first_direction not in ("starboard", "port"):
        raise ValueError("first_direction must be 'starboard' or 'port'")
    direction = -1.0 if first_direction == "starboard" else 1.0
    rudder_limit = math.radians(rudder_deg)
    state = initial_state()
    rudder_rate = _rudder_rate_for_mode(rudder_mode)
    actuator = (
        M1102RudderActuator(max_rate_deg_s=rudder_rate)
        if rudder_rate is not None
        else None
    )
    commanded = direction * rudder_limit
    previous_heading = state.heading_rad
    unwrapped_heading = 0.0
    reversal_count = 0
    t_a_prime = None
    first_overshoot = None
    second_overshoot = None
    first_peak = 0.0
    second_peak = 0.0
    previous_directed_yaw = 0.0

    for index in range(int(round(duration_s / dt_s))):
        actual_rudder = _rudder_input(commanded, dt_s, actuator)
        try:
            state = model.step(state, actual_rudder, N_P_RPS, dt_s)
        except (ArithmeticError, FloatingPointError, OverflowError) as exc:
            return {
                "status": "diverged",
                "time_s": (index + 1) * dt_s,
                "reason": str(exc),
                "last_state": state.model_dump(),
            }
        if not _valid_state(state):
            return {
                "status": "diverged",
                "time_s": (index + 1) * dt_s,
                "reason": "non-finite or unbounded state",
                "last_state": state.model_dump(),
            }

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
            t_a_prime = time_s * U0_MPS / model.lpp_m
            commanded = -direction * rudder_limit
            reversal_count = 1
        elif reversal_count == 1:
            first_peak = max(first_peak, directed_heading)
            if (
                previous_directed_yaw > 0.0
                and directed_yaw <= 0.0
                and first_peak > rudder_limit
            ):
                first_overshoot = math.degrees(first_peak - rudder_limit)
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
                second_overshoot = math.degrees(second_peak - rudder_limit)
                return {
                    "status": "completed",
                    "rudder_mode": rudder_mode,
                    "rudder_rate_deg_s": rudder_rate,
                    "rudder_deg": rudder_deg,
                    "first_direction": first_direction,
                    "t_A_prime": t_a_prime,
                    "first_overshoot_deg": first_overshoot,
                    "second_overshoot_deg": second_overshoot,
                    "first_heading_peak_deg": math.degrees(first_peak),
                    "second_heading_peak_deg": math.degrees(second_peak),
                    "completed_reversals": reversal_count,
                }
        previous_directed_yaw = directed_yaw

    return {
        "status": "incomplete",
        "rudder_mode": rudder_mode,
        "rudder_rate_deg_s": rudder_rate,
        "rudder_deg": rudder_deg,
        "first_direction": first_direction,
        "t_A_prime": t_a_prime,
        "first_overshoot_deg": first_overshoot,
        "second_overshoot_deg": second_overshoot,
        "completed_reversals": reversal_count,
    }


def _relative_error(actual: object, target: float) -> float | None:
    if not isinstance(actual, (int, float)) or not math.isfinite(actual):
        return None
    return 100.0 * (actual - target) / target


def _compare_with_table36(report: dict[str, object]) -> dict[str, object]:
    comparisons = {}
    for maneuver, target_metrics in TABLE36.items():
        actual = report.get(maneuver, {})
        comparisons[maneuver] = {
            metric: {
                "actual": actual.get(metric),
                "table36": target,
                "relative_error_percent": _relative_error(actual.get(metric), target),
            }
            for metric, target in target_metrics.items()
        }
    return comparisons


BEST_CANDIDATE_BRANCH = (
    "drift=figure13_consistent|R0=physical_drag|rudder=rate_11p6"
)
CLOSE_REPRODUCTION_MAX_ERROR_PERCENT = 3.5


def validate_close_reproduction(report: dict[str, object]) -> list[str]:
    """Fail closed unless the source-supported candidate reproduces Table 36."""
    errors = []
    branches = report.get("branches", {})
    if not isinstance(branches, dict):
        return ["branch result mapping is missing"]
    branch = branches.get(BEST_CANDIDATE_BRANCH)
    if not isinstance(branch, dict):
        return [f"best candidate branch is missing: {BEST_CANDIDATE_BRANCH}"]

    required_manoeuvres = (
        "turning_35_starboard",
        "turning_35_port",
        "zigzag_10_10_starboard",
        "zigzag_10_10_port",
        "zigzag_20_20_starboard",
        "zigzag_20_20_port",
    )
    for manoeuvre in required_manoeuvres:
        result = branch.get(manoeuvre, {})
        if not isinstance(result, dict) or result.get("status") != "completed":
            errors.append(f"{manoeuvre} did not complete")

    comparison = branch.get("table36_comparison", {})
    if not isinstance(comparison, dict):
        return errors + ["Table 36 comparison mapping is missing"]

    observed_errors = []
    for manoeuvre, metrics in comparison.items():
        if not isinstance(metrics, dict):
            errors.append(f"{manoeuvre} comparison is invalid")
            continue
        for metric, item in metrics.items():
            value = item.get("relative_error_percent") if isinstance(item, dict) else None
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                errors.append(f"{manoeuvre}.{metric} has no finite comparison error")
                continue
            observed_errors.append(abs(float(value)))

    if not observed_errors:
        errors.append("no finite Table 36 comparison errors were produced")
    elif max(observed_errors) > CLOSE_REPRODUCTION_MAX_ERROR_PERCENT:
        errors.append(
            "maximum Table 36 relative error "
            f"{max(observed_errors):.3f}% exceeds "
            f"{CLOSE_REPRODUCTION_MAX_ERROR_PERCENT:.1f}%"
        )
    return errors


def run_validation(dt_s: float, turning_duration_s: float, zigzag_duration_s: float):
    branches = {}
    for drift_mode in DRIFT_MODES:
        for resistance_mode in RESISTANCE_MODES:
            for rudder_mode in RUDDER_MODES:
                model = NeltonM1102ReferenceModel(
                    resistance_sign_mode=resistance_mode,
                    drift_angle_sign_mode=drift_mode,
                )
                key = (
                    f"drift={drift_mode}|R0={resistance_mode}|rudder={rudder_mode}"
                )
                report = {
                    "drift_angle_sign_mode": drift_mode,
                    "resistance_sign_mode": resistance_mode,
                    "rudder_mode": rudder_mode,
                    "turning_35_starboard": simulate_turning_circle(
                        model, "starboard", dt_s, turning_duration_s, rudder_mode
                    ),
                    "turning_35_port": simulate_turning_circle(
                        model, "port", dt_s, turning_duration_s, rudder_mode
                    ),
                    "zigzag_10_10_starboard": simulate_zigzag(
                        model, 10.0, "starboard", dt_s, zigzag_duration_s, rudder_mode
                    ),
                    "zigzag_10_10_port": simulate_zigzag(
                        model, 10.0, "port", dt_s, zigzag_duration_s, rudder_mode
                    ),
                    "zigzag_20_20_starboard": simulate_zigzag(
                        model, 20.0, "starboard", dt_s, zigzag_duration_s, rudder_mode
                    ),
                    "zigzag_20_20_port": simulate_zigzag(
                        model, 20.0, "port", dt_s, zigzag_duration_s, rudder_mode
                    ),
                }
                comparisons = {
                    "turning_35_starboard": report["turning_35_starboard"],
                    "turning_35_port": report["turning_35_port"],
                    "zigzag_10_10_starboard": report["zigzag_10_10_starboard"],
                    "zigzag_10_10_port": report["zigzag_10_10_port"],
                    "zigzag_20_20_starboard": report["zigzag_20_20_starboard"],
                    "zigzag_20_20_port": report["zigzag_20_20_port"],
                }
                report["table36_comparison"] = _compare_with_table36(comparisons)
                branches[key] = report
    return {
        "reference": "Kołodziej 2024 PhD thesis, M1102, Tables 35-36",
        "dt_s": dt_s,
        "turning_duration_s": turning_duration_s,
        "zigzag_duration_s": zigzag_duration_s,
        "table36_targets": TABLE36,
        "zigzag_overshoot_definition": (
            "OSA is the peak heading beyond the commanded zig-zag heading: "
            "absolute peak heading minus the commanded 10 or 20 degree heading."
        ),
        "branches": branches,
        "interpretation": (
            "This is a source-ambiguity audit. No branch is certified as exact until "
            "its equation conventions and manoeuvring indices are reconciled with "
            "the thesis and, if necessary, the author."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dt-s", type=float, default=0.01)
    parser.add_argument("--turning-duration-s", type=float, default=100.0)
    parser.add_argument("--zigzag-duration-s", type=float, default=80.0)
    parser.add_argument("--json-out", type=Path)
    parser.add_argument(
        "--require-close-reproduction",
        action="store_true",
        help="Fail unless the Figure 13 / physical-drag / 11.6 deg/s branch matches Table 36",
    )
    args = parser.parse_args()

    if (
        args.dt_s <= 0.0
        or args.turning_duration_s <= 0.0
        or args.zigzag_duration_s <= 0.0
    ):
        parser.error("time step and simulation durations must be positive")

    report = run_validation(
        args.dt_s,
        args.turning_duration_s,
        args.zigzag_duration_s,
    )
    acceptance_errors = validate_close_reproduction(report)
    report["close_reproduction_acceptance"] = {
        "passed": not acceptance_errors,
        "maximum_allowed_relative_error_percent": CLOSE_REPRODUCTION_MAX_ERROR_PERCENT,
        "errors": acceptance_errors,
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    if args.require_close_reproduction and acceptance_errors:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
