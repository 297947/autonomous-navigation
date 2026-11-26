#!/usr/bin/env python3
"""Run paired calm-water KVLCC2 maneuvering tests with pymaneuvering and ShipMMG.

Both backends receive the same mapped principal particulars, coefficients, initial
state, propeller rate and rudder schedule. The implementations use different MMG
equation details and integrators; their discrepancy is diagnostic, not a pass/fail
truth metric. Trusted model-test/sea-trial data are still required for validation.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import platform
import shutil
from dataclasses import asdict, is_dataclass
from importlib.metadata import PackageNotFoundError, version
from math import isfinite, pi
from pathlib import Path
from typing import Any

from shipnav.experiments.mmg_metrics import compare_traces, maneuver_metrics, wrap_pi
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter
from shipnav.ship_model.shipmmg_adapter import ShipMMGAdapter
from shipnav.ship_model.upstream_patches import PYMANEUVERING_PATCH_ID


def package_version(name: str) -> str:
    try:
        return version(name)
    except PackageNotFoundError:
        return "unknown"


def upstream_revisions() -> dict[str, str | None]:
    manifest = Path(__file__).resolve().parents[1] / "configs" / "upstreams.json"
    if not manifest.exists():
        return {}
    data = json.loads(manifest.read_text(encoding="utf-8"))
    return {
        item["name"]: item.get("pinned_revision")
        for item in data.get("repositories", [])
        if item.get("name") in {"pymaneuvering", "shipmmg"}
    }


def state_row(
    time_s: float,
    state: ShipState,
    heading_unwrapped_rad: float,
    rudder_angle_rad: float,
    propeller_rps: float,
) -> dict[str, float]:
    return {
        "time_s": float(time_s),
        "x_m": float(state.x_m),
        "y_m": float(state.y_m),
        "heading_rad": float(state.heading_rad),
        "heading_unwrapped_rad": float(heading_unwrapped_rad),
        "surge_mps": float(state.surge_mps),
        "sway_mps": float(state.sway_mps),
        "yaw_rate_radps": float(state.yaw_rate_radps),
        "rudder_angle_rad": float(rudder_angle_rad),
        "propeller_rps": float(propeller_rps),
    }


def step_with_rudder_rate(
    adapter: Any,
    state: ShipState,
    target_rudder_rad: float,
    propeller_rps: float,
    dt_s: float,
    current_rudder_rad: float,
    rudder_rate_radps: float | None,
    rudder_substep_s: float,
) -> tuple[ShipState, float]:
    """Advance one output interval while applying a finite rudder actuator rate.

    The commanded rudder is held constant once reached. During a ramp, the interval
    is subdivided into zero-order-hold steps no larger than rudder_substep_s.
    """
    if rudder_rate_radps is None or abs(target_rudder_rad - current_rudder_rad) <= 1e-12:
        return (
            adapter.step(
                state,
                rudder_angle_rad=float(target_rudder_rad),
                propeller_rps=float(propeller_rps),
                time_step_s=float(dt_s),
            ),
            float(target_rudder_rad),
        )

    remaining_s = float(dt_s)
    applied_rudder = float(current_rudder_rad)
    while remaining_s > 1e-12 and abs(target_rudder_rad - applied_rudder) > 1e-12:
        ramp_remaining_s = abs(target_rudder_rad - applied_rudder) / rudder_rate_radps
        substep_s = min(rudder_substep_s, remaining_s, ramp_remaining_s)
        step_direction = 1.0 if target_rudder_rad > applied_rudder else -1.0
        next_rudder = applied_rudder + step_direction * rudder_rate_radps * substep_s
        if abs(target_rudder_rad - next_rudder) <= 1e-12:
            next_rudder = float(target_rudder_rad)
        state = adapter.step(
            state,
            rudder_angle_rad=float(next_rudder),
            propeller_rps=float(propeller_rps),
            time_step_s=float(substep_s),
        )
        applied_rudder = float(next_rudder)
        remaining_s -= substep_s

    if remaining_s > 1e-12:
        state = adapter.step(
            state,
            rudder_angle_rad=float(target_rudder_rad),
            propeller_rps=float(propeller_rps),
            time_step_s=float(remaining_s),
        )
        applied_rudder = float(target_rudder_rad)
    return state, applied_rudder


def simulate_schedule(
    adapter: Any,
    initial_state: ShipState,
    controls_rad: list[float],
    propeller_rps: float,
    dt_s: float,
    *,
    rudder_rate_radps: float | None = None,
    rudder_substep_s: float = 0.1,
) -> list[dict[str, float]]:
    state = initial_state
    unwrapped_heading = float(state.heading_rad)
    applied_rudder = 0.0
    rows = [state_row(0.0, state, unwrapped_heading, applied_rudder, propeller_rps)]
    for index, rudder_command in enumerate(controls_rad):
        next_state, applied_rudder = step_with_rudder_rate(
            adapter,
            state,
            float(rudder_command),
            float(propeller_rps),
            float(dt_s),
            applied_rudder,
            rudder_rate_radps,
            rudder_substep_s,
        )
        unwrapped_heading += wrap_pi(next_state.heading_rad - state.heading_rad)
        state = next_state
        rows.append(
            state_row((index + 1) * dt_s, state, unwrapped_heading, applied_rudder, propeller_rps)
        )
    return rows


def make_zigzag_schedule(
    reference_adapter: Any,
    initial_state: ShipState,
    propeller_rps: float,
    dt_s: float,
    steps: int,
    rudder_amplitude_rad: float,
    heading_amplitude_rad: float,
    *,
    rudder_rate_radps: float | None = None,
    rudder_substep_s: float = 0.1,
) -> tuple[list[float], list[dict[str, float | int]], list[dict[str, float]]]:
    """Generate a standard alternating-rudder schedule using the reference backend."""
    controls: list[float] = []
    switches: list[dict[str, float | int]] = []
    state = initial_state
    unwrapped_heading = float(state.heading_rad)
    rows = [state_row(0.0, state, unwrapped_heading, 0.0, propeller_rps)]
    direction = 1
    applied_rudder = 0.0

    for index in range(steps):
        rudder_command = direction * rudder_amplitude_rad
        controls.append(rudder_command)
        next_state, applied_rudder = step_with_rudder_rate(
            reference_adapter,
            state,
            rudder_command,
            propeller_rps,
            dt_s,
            applied_rudder,
            rudder_rate_radps,
            rudder_substep_s,
        )
        unwrapped_heading += wrap_pi(next_state.heading_rad - state.heading_rad)
        state = next_state
        rows.append(
            state_row((index + 1) * dt_s, state, unwrapped_heading, applied_rudder, propeller_rps)
        )
        heading_change = unwrapped_heading - initial_state.heading_rad

        if direction > 0 and heading_change >= heading_amplitude_rad:
            direction = -1
            switches.append({
                "step_index": index + 1,
                "target_heading_change_rad": heading_amplitude_rad,
                "new_direction": direction,
            })
        elif direction < 0 and heading_change <= -heading_amplitude_rad:
            direction = 1
            switches.append({
                "step_index": index + 1,
                "target_heading_change_rad": -heading_amplitude_rad,
                "new_direction": direction,
            })

    return controls, switches, rows


def experiment_run_tag(preset: str, experiment_config: dict[str, Any]) -> str:
    """Create a readable, collision-resistant directory name from all result-affecting inputs."""
    payload = json.dumps(
        experiment_config,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=True,
        allow_nan=False,
    ).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()[:12]
    return (
        f"{preset}_U{float(experiment_config['initial_speed_mps']):.3f}"
        f"_nps{float(experiment_config['propeller_rps']):.4f}"
        f"_xR{float(experiment_config['rudder_x_over_lpp']):.3f}"
        f"_dt{float(experiment_config['time_step_s']):.3f}_{digest}"
    )


def write_csv(path: Path, rows: list[dict[str, float]]) -> None:
    if not rows:
        raise ValueError("Cannot write an empty maneuver trace.")
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preset", choices=["KVLCC2_FULL", "KVLCC2_L64"], default="KVLCC2_FULL")
    parser.add_argument("--speed-mps", type=float, required=True, help="Initial surge speed for the selected benchmark condition [m/s].")
    parser.add_argument("--propeller-rps", type=float, default=None)
    parser.add_argument("--dt-s", type=float, default=1.0)
    parser.add_argument("--straight-duration-s", type=float, default=120.0)
    parser.add_argument("--turn-duration-s", type=float, default=600.0)
    parser.add_argument("--zigzag-duration-s", type=float, default=800.0)
    parser.add_argument("--turn-rudder-deg", type=float, default=35.0)
    parser.add_argument(
        "--rudder-x-over-lpp",
        type=float,
        default=-0.5,
        help="ShipMMG x_R/Lpp; paired pymaneuvering comparison currently requires -0.5 because that arm is hard-coded upstream.",
    )
    parser.add_argument("--zigzag-rudder-deg", type=float, default=10.0)
    parser.add_argument("--zigzag-heading-deg", type=float, choices=[10.0, 20.0], default=10.0)
    parser.add_argument(
        "--rudder-rate-deg-s",
        type=float,
        default=None,
        help="Maximum physical rudder rate [deg/s]; omit only for an ideal instantaneous actuator.",
    )
    parser.add_argument(
        "--rudder-substep-s",
        type=float,
        default=0.1,
        help="Maximum integration substep while the rudder is moving (default: 0.1 s).",
    )
    parser.add_argument("--output-dir", type=Path, default=Path("results/mmg_validation"))
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete and replace an existing directory for the exact same experiment configuration.",
    )
    parser.add_argument("--max-steps", type=int, default=10000)
    args = parser.parse_args()

    if args.dt_s <= 0 or not isfinite(args.dt_s):
        parser.error("--dt-s must be finite and positive.")
    durations = {
        "straight": args.straight_duration_s,
        "turning": args.turn_duration_s,
        "zigzag": args.zigzag_duration_s,
    }
    if any(value <= 0 or not isfinite(value) for value in durations.values()):
        parser.error("All maneuver durations must be finite and positive.")
    step_counts = {name: int(round(duration / args.dt_s)) for name, duration in durations.items()}
    if any(count < 2 or count > args.max_steps for count in step_counts.values()):
        parser.error("Each maneuver must have 2..--max-steps integration steps.")

    speed = args.speed_mps
    if speed <= 0 or not isfinite(speed):
        parser.error("--speed-mps must be finite and positive.")
    if not isfinite(args.turn_rudder_deg) or abs(args.turn_rudder_deg) < 1e-9:
        parser.error("--turn-rudder-deg must be finite and non-zero.")
    if not isfinite(args.rudder_x_over_lpp):
        parser.error("--rudder-x-over-lpp must be finite.")
    if abs(args.rudder_x_over_lpp + 0.5) > 1e-9:
        parser.error(
            "The paired pymaneuvering comparison currently requires x_R/Lpp=-0.5; "
            "the inspected upstream yaw-moment equation hard-codes this arm."
        )
    if not isfinite(args.zigzag_rudder_deg) or args.zigzag_rudder_deg <= 0:
        parser.error("--zigzag-rudder-deg must be finite and positive.")
    if args.rudder_rate_deg_s is not None and (
        not isfinite(args.rudder_rate_deg_s) or args.rudder_rate_deg_s <= 0
    ):
        parser.error("--rudder-rate-deg-s must be finite and positive when supplied.")
    if not isfinite(args.rudder_substep_s) or args.rudder_substep_s <= 0:
        parser.error("--rudder-substep-s must be finite and positive.")
    rudder_rate_radps = (
        None if args.rudder_rate_deg_s is None else args.rudder_rate_deg_s * pi / 180.0
    )

    # Instantiate the upstream pymaneuvering benchmark first. ShipMMG parameters
    # are mapped from this exact vessel object to avoid comparing different ship scales.
    pym_adapter = PymaneuveringAdapter.from_preset(args.preset)
    pym_backend = pym_adapter.backend
    nps = (
        float(args.propeller_rps)
        if args.propeller_rps is not None
        else float(pym_backend.nps_from_u(speed))
    )
    if nps <= 0 or not isfinite(nps):
        parser.error("Resolved propeller rate must be finite and positive.")
    initial_uvr_derivative = pym_backend.dynamics(
        X=[speed, 0.0, 0.0],
        psi=0.0,
        delta=0.0,
        h=None,
        nps=nps,
        fl_psi=0.0,
        fl_vel=0.0,
        w_vel=0.0,
        beta_w=0.0,
    )
    if len(initial_uvr_derivative) != 3 or not all(
        isfinite(float(value)) for value in initial_uvr_derivative
    ):
        parser.error("pymaneuvering returned invalid initial calm-water MMG derivatives.")
    initial_surge_acceleration = float(initial_uvr_derivative[0])

    shipmmg_adapter = ShipMMGAdapter.from_pymaneuvering_adapter(
        pym_adapter,
        coordinate_convention="enu",
        method="RK45",
        x_R_over_Lpp=args.rudder_x_over_lpp,
    )
    initial = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=speed, sway_mps=0.0, yaw_rate_radps=0.0,
    )

    experiment_config: dict[str, Any] = {
        "preset": args.preset,
        "initial_speed_mps": speed,
        "propeller_rps": nps,
        "propeller_rate_source": (
            "explicit --propeller-rps"
            if args.propeller_rps is not None
            else "pymaneuvering.nps_from_u(initial_speed)"
        ),
        "time_step_s": args.dt_s,
        "duration_s": durations,
        "turn_rudder_deg": args.turn_rudder_deg,
        "zigzag_rudder_deg": args.zigzag_rudder_deg,
        "zigzag_heading_deg": args.zigzag_heading_deg,
        "rudder_rate_deg_s": args.rudder_rate_deg_s,
        "rudder_substep_s": args.rudder_substep_s if args.rudder_rate_deg_s is not None else None,
        "rudder_x_over_lpp": args.rudder_x_over_lpp,
        "integration_methods": {
            "pymaneuvering": "MMGModel.pstep",
            "shipmmg": "scipy.solve_ivp/RK45",
        },
        "runtime_fingerprint": {
            "python_version": platform.python_version(),
            "numpy_version": package_version("numpy"),
            "scipy_version": package_version("scipy"),
            "pymaneuvering_version": package_version("pymaneuvering"),
            "shipmmg_version": package_version("shipmmg"),
            "upstream_revisions": upstream_revisions(),
            "local_upstream_patches": [PYMANEUVERING_PATCH_ID],
        },
    }
    run_tag = experiment_run_tag(args.preset, experiment_config)
    run_root = args.output_dir / run_tag
    if run_root.exists() and any(run_root.iterdir()):
        if not args.overwrite:
            parser.error(
                f"Experiment output already exists: {run_root}. "
                "Use a different configuration/output directory or pass --overwrite explicitly."
            )
        shutil.rmtree(run_root)
    run_root.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {
        "experiment_id": run_tag.rsplit("_", 1)[-1],
        "experiment_config": experiment_config,
        "preset": args.preset,
        "initial_speed_mps": speed,
        "propeller_rps": nps,
        "initial_calm_water_surge_acceleration_mps2": initial_surge_acceleration,
        "initial_equilibrium_note": (
            "Residual is evaluated with pymaneuvering dynamics at the initial state; "
            "it does not imply that the ShipMMG backend is in equilibrium at the same nps."
        ),
        "time_step_s": args.dt_s,
        "turn_rudder_deg": args.turn_rudder_deg,
        "zigzag_rudder_deg": args.zigzag_rudder_deg,
        "zigzag_heading_deg": args.zigzag_heading_deg,
        "rudder_rate_deg_s": args.rudder_rate_deg_s,
        "rudder_substep_s": args.rudder_substep_s if args.rudder_rate_deg_s is not None else None,
        "rudder_actuator_note": (
            "Rudder setpoint is rate-limited; ramps are integrated with zero-order-hold substeps."
            if args.rudder_rate_deg_s is not None
            else "Ideal instantaneous rudder actuator; no rate limit applied."
        ),
        "shipmmg_x_R_over_Lpp": args.rudder_x_over_lpp,
        "shipmmg_x_R_source": (
            "explicit CLI argument; default -0.5 matches pymaneuvering's yaw-moment equation and ShipMMG's KVLCC2 example"
            if args.rudder_x_over_lpp == -0.5
            else "explicit CLI argument; verify against selected vessel documentation"
        ),
        "pymaneuvering_vessel_parameters": (
            asdict(pym_backend.vessel)
            if is_dataclass(pym_backend.vessel)
            else vars(pym_backend.vessel)
        ),
        "integration_methods": {
            "pymaneuvering": "MMGModel.pstep: explicit body-velocity Euler increment + trapezoidal earth-fixed position update",
            "shipmmg": "scipy.solve_ivp with RK45 over each constant-control interval",
        },
        "duration_s": durations,
        "propeller_rate_source": "explicit --propeller-rps" if args.propeller_rps is not None else "pymaneuvering.nps_from_u(initial_speed)",
        "python_version": platform.python_version(),
        "numpy_version": package_version("numpy"),
        "scipy_version": package_version("scipy"),
        "pymaneuvering_version": package_version("pymaneuvering"),
        "shipmmg_version": package_version("shipmmg"),
        "upstream_revisions": upstream_revisions(),
        "shipmmg_parameter_mapping_notes": shipmmg_adapter.parameter_mapping_notes,
        "model_comparison_warning": (
            "The two backends use different MMG equation details and integration methods. "
            "RMSE values are implementation discrepancies, not proof that either model is correct."
        ),
    }

    for mode in ("straight", "turning", "zigzag"):
        steps = step_counts[mode]
        mode_dir = run_root / mode
        mode_dir.mkdir(parents=True, exist_ok=True)

        if mode == "straight":
            controls = [0.0] * steps
            pym_rows = simulate_schedule(
                pym_adapter, initial, controls, nps, args.dt_s,
                rudder_rate_radps=rudder_rate_radps,
                rudder_substep_s=args.rudder_substep_s,
            )
        elif mode == "turning":
            controls = [args.turn_rudder_deg * pi / 180.0] * steps
            pym_rows = simulate_schedule(
                pym_adapter, initial, controls, nps, args.dt_s,
                rudder_rate_radps=rudder_rate_radps,
                rudder_substep_s=args.rudder_substep_s,
            )
        else:
            controls, pym_switches, pym_rows = make_zigzag_schedule(
                pym_adapter,
                initial,
                nps,
                args.dt_s,
                steps,
                args.zigzag_rudder_deg * pi / 180.0,
                args.zigzag_heading_deg * pi / 180.0,
                rudder_rate_radps=rudder_rate_radps,
                rudder_substep_s=args.rudder_substep_s,
            )
            ship_independent_controls, ship_switches, ship_independent_rows = make_zigzag_schedule(
                shipmmg_adapter,
                initial,
                nps,
                args.dt_s,
                steps,
                args.zigzag_rudder_deg * pi / 180.0,
                args.zigzag_heading_deg * pi / 180.0,
                rudder_rate_radps=rudder_rate_radps,
                rudder_substep_s=args.rudder_substep_s,
            )

        # Replay exactly the same rudder and propeller schedule on both backends.
        # This paired trace isolates response differences under identical inputs.
        shipmmg_rows = simulate_schedule(
            shipmmg_adapter, initial, controls, nps, args.dt_s,
            rudder_rate_radps=rudder_rate_radps,
            rudder_substep_s=args.rudder_substep_s,
        )
        write_csv(mode_dir / "pymaneuvering.csv", pym_rows)
        write_csv(mode_dir / "shipmmg.csv", shipmmg_rows)
        with (mode_dir / "control_schedule.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=["step", "time_s", "rudder_command_rad", "rudder_rate_deg_s", "propeller_rps"])
            writer.writeheader()
            for index, rudder in enumerate(controls):
                writer.writerow({
                    "step": index,
                    "time_s": index * args.dt_s,
                    "rudder_command_rad": rudder,
                    "rudder_rate_deg_s": args.rudder_rate_deg_s,
                    "propeller_rps": nps,
                })

        mode_summary: dict[str, Any] = {
            "step_count": steps,
            "actual_duration_s": steps * args.dt_s,
        }
        if mode == "zigzag":
            write_csv(mode_dir / "shipmmg_independent_zigzag.csv", ship_independent_rows)
            with (mode_dir / "shipmmg_independent_control_schedule.csv").open(
                "w", newline="", encoding="utf-8"
            ) as handle:
                writer = csv.DictWriter(
                    handle, fieldnames=["step", "time_s", "rudder_command_rad", "rudder_rate_deg_s", "propeller_rps"]
                )
                writer.writeheader()
                for index, rudder in enumerate(ship_independent_controls):
                    writer.writerow({
                        "step": index,
                        "time_s": index * args.dt_s,
                        "rudder_command_rad": rudder,
                        "rudder_rate_deg_s": args.rudder_rate_deg_s,
                        "propeller_rps": nps,
                    })
            mode_summary.update({
                "pymaneuvering_independent_zigzag": maneuver_metrics(
                    pym_rows, "zigzag", zigzag_switches=pym_switches
                ),
                "shipmmg_independent_zigzag": maneuver_metrics(
                    ship_independent_rows, "zigzag", zigzag_switches=ship_switches
                ),
                "pymaneuvering_switch_events": pym_switches,
                "shipmmg_switch_events": ship_switches,
                "paired_input_difference": compare_traces(pym_rows, shipmmg_rows),
                "paired_schedule_note": (
                    "pymaneuvering-generated rudder schedule is replayed unchanged on ShipMMG "
                    "for paired RMSE; each backend also has an independent threshold-triggered "
                    "zig-zag run for its own overshoot metrics."
                ),
            })
        else:
            mode_summary.update({
                "pymaneuvering": maneuver_metrics(
                    pym_rows, mode, turn_sign=1 if args.turn_rudder_deg >= 0 else -1
                ),
                "shipmmg": maneuver_metrics(
                    shipmmg_rows, mode, turn_sign=1 if args.turn_rudder_deg >= 0 else -1
                ),
                "paired_input_difference": compare_traces(pym_rows, shipmmg_rows),
            })
        (mode_dir / "summary.json").write_text(
            json.dumps(mode_summary, ensure_ascii=False, indent=2, allow_nan=False),
            encoding="utf-8",
        )
        summary[mode] = mode_summary
        print(f"[{mode}] results: {mode_dir}")
        print(json.dumps(mode_summary["paired_input_difference"], indent=2))

    summary_path = run_root / "benchmark_summary.json"
    summary_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )
    print(f"Benchmark summary: {summary_path}")
    print("NOTE: benchmark vessel only; do not use KVLCC2 parameters as the thesis target ship.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
