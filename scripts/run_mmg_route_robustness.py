"""Run one-factor-at-a-time robustness sweeps for ENC-derived MMG route tracking."""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from collections import Counter
from pathlib import Path
from typing import Any

from shipnav.experiments.route_robustness import build_route_robustness_scenarios


def _parse_float_list(value: str, *, argument_name: str) -> list[float]:
    try:
        parsed = [float(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"{argument_name} must be a comma-separated list of numbers"
        ) from exc
    if not parsed or not all(math.isfinite(item) for item in parsed):
        raise argparse.ArgumentTypeError(
            f"{argument_name} must contain at least one finite number"
        )
    return parsed


def _parse_string_list(value: str, *, argument_name: str) -> list[str]:
    parsed = [item.strip() for item in value.split(",") if item.strip()]
    if not parsed:
        raise argparse.ArgumentTypeError(
            f"{argument_name} must contain at least one comma-separated value"
        )
    return parsed


def _parse_candidate_ids(value: str) -> list[int]:
    try:
        parsed = [int(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("--candidate-ids must be comma-separated integers") from exc
    if not parsed or any(candidate_id < 1 for candidate_id in parsed):
        raise argparse.ArgumentTypeError("--candidate-ids must contain positive integer IDs")
    if len(parsed) != len(set(parsed)):
        raise argparse.ArgumentTypeError("--candidate-ids must not contain duplicates")
    return parsed


def _filter_scenarios(
    scenarios: tuple[Any, ...],
    excluded_scenario_ids: set[str],
) -> tuple[Any, ...]:
    """Drop explicitly excluded scenarios, rejecting unknown IDs."""
    known = {scenario.scenario_id for scenario in scenarios}
    unknown = excluded_scenario_ids - known
    if unknown:
        raise ValueError(f"unknown scenario IDs requested for exclusion: {sorted(unknown)}")
    selected = tuple(
        scenario for scenario in scenarios
        if scenario.scenario_id not in excluded_scenario_ids
    )
    if not selected:
        raise ValueError("scenario exclusion removed every robustness condition")
    return selected


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"Refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0])
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _as_float(row: dict[str, str], key: str) -> float:
    value = float(row[key])
    if not math.isfinite(value):
        raise ValueError(f"Non-finite {key!r} in route-feasibility result")
    return value


def _summarize_by_scenario(
    rows: list[dict[str, Any]],
    scenarios: tuple[RouteRobustnessScenario, ...],
) -> list[dict[str, Any]]:
    output: list[dict[str, Any]] = []
    for scenario in scenarios:
        selected = [row for row in rows if row["scenario_id"] == scenario.scenario_id]
        if not selected:
            raise RuntimeError(f"No route results for scenario {scenario.scenario_id}")
        failures = Counter(
            str(row["failure_reason"])
            for row in selected
            if not bool(row["feasible"])
        )
        output.append(
            {
                "scenario_id": scenario.scenario_id,
                "scenario_type": scenario.scenario_type,
                "speed_mps": scenario.speed_mps,
                "initial_heading_offset_deg": scenario.initial_heading_offset_deg,
                "heading_kp": scenario.heading_kp,
                "yaw_rate_kd": scenario.yaw_rate_kd,
                "candidate_count": len(selected),
                "feasible_count": sum(bool(row["feasible"]) for row in selected),
                "pass_rate": sum(bool(row["feasible"]) for row in selected) / len(selected),
                "max_cross_track_m": max(float(row["max_cross_track_m"]) for row in selected),
                "max_rudder_deg": max(float(row["max_rudder_deg"]) for row in selected),
                "max_rudder_rate_deg_s": max(
                    float(row["max_rudder_rate_deg_s"]) for row in selected
                ),
                "max_yaw_rate_radps": max(
                    float(row["max_yaw_rate_radps"]) for row in selected
                ),
                "minimum_signed_buffer_clearance_m": min(
                    float(row["min_signed_buffer_clearance_m"])
                    for row in selected
                    if row["min_signed_buffer_clearance_m"] is not None
                ) if any(row["min_signed_buffer_clearance_m"] is not None for row in selected) else "",
                "max_outside_excursion_depth_m": max(
                    float(row["max_outside_excursion_depth_m"]) for row in selected
                ),
                "total_unsafe_segment_length_m": sum(
                    float(row["total_unsafe_segment_length_m"]) for row in selected
                ),
                "unsafe_segment_count": sum(
                    int(row["unsafe_segment_count"]) for row in selected
                ),
                "unsafe_duration_s": sum(
                    float(row["unsafe_duration_s"]) for row in selected
                ),
                "minimum_legacy_unsigned_boundary_distance_m": min(
                    float(row["min_legacy_unsigned_boundary_distance_m"])
                    for row in selected
                    if row["min_legacy_unsigned_boundary_distance_m"] is not None
                ) if any(row["min_legacy_unsigned_boundary_distance_m"] is not None for row in selected) else "",
                "max_unsafe_segment_length_m": max(
                    float(row["unsafe_segment_length_m"]) for row in selected
                ),
                "max_simulation_time_s": max(
                    float(row["simulation_time_s"]) for row in selected
                ),
                "failure_reasons_json": json.dumps(
                    dict(sorted(failures.items())), ensure_ascii=False
                ),
            }
        )
    return output


def _summarize_by_candidate(
    rows: list[dict[str, Any]],
    scenarios: tuple[RouteRobustnessScenario, ...],
) -> list[dict[str, Any]]:
    candidate_ids = sorted({int(row["candidate_id"]) for row in rows})
    output: list[dict[str, Any]] = []
    for candidate_id in candidate_ids:
        selected = [row for row in rows if int(row["candidate_id"]) == candidate_id]
        pass_count = sum(bool(row["feasible"]) for row in selected)
        output.append(
            {
                "candidate_id": candidate_id,
                "scenario_count": len(selected),
                "feasible_count": pass_count,
                "pass_rate": pass_count / len(selected),
                "robust_across_all_scenarios": pass_count == len(scenarios),
                "max_cross_track_m": max(float(row["max_cross_track_m"]) for row in selected),
                "max_rudder_deg": max(float(row["max_rudder_deg"]) for row in selected),
                "max_rudder_rate_deg_s": max(
                    float(row["max_rudder_rate_deg_s"]) for row in selected
                ),
                "max_yaw_rate_radps": max(
                    float(row["max_yaw_rate_radps"]) for row in selected
                ),
                "minimum_signed_buffer_clearance_m": min(
                    float(row["min_signed_buffer_clearance_m"])
                    for row in selected
                    if row["min_signed_buffer_clearance_m"] is not None
                ) if any(row["min_signed_buffer_clearance_m"] is not None for row in selected) else "",
                "max_outside_excursion_depth_m": max(
                    float(row["max_outside_excursion_depth_m"]) for row in selected
                ),
                "total_unsafe_segment_length_m": sum(
                    float(row["total_unsafe_segment_length_m"]) for row in selected
                ),
                "unsafe_segment_count": sum(
                    int(row["unsafe_segment_count"]) for row in selected
                ),
                "unsafe_duration_s": sum(
                    float(row["unsafe_duration_s"]) for row in selected
                ),
                "minimum_legacy_unsigned_boundary_distance_m": min(
                    float(row["min_legacy_unsigned_boundary_distance_m"])
                    for row in selected
                    if row["min_legacy_unsigned_boundary_distance_m"] is not None
                ) if any(row["min_legacy_unsigned_boundary_distance_m"] is not None for row in selected) else "",
                "max_unsafe_segment_length_m": max(
                    float(row["unsafe_segment_length_m"]) for row in selected
                ),
                "failure_scenarios": json.dumps(
                    sorted(
                        str(row["scenario_id"])
                        for row in selected
                        if not bool(row["feasible"])
                    )
                ),
            }
        )
    return output


def _plot_pass_matrix(
    path: Path,
    rows: list[dict[str, Any]],
    scenarios: tuple[RouteRobustnessScenario, ...],
) -> None:
    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt
    import numpy as np

    candidate_ids = sorted({int(row["candidate_id"]) for row in rows})
    scenario_ids = [scenario.scenario_id for scenario in scenarios]
    lookup = {
        (int(row["candidate_id"]), str(row["scenario_id"])): bool(row["feasible"])
        for row in rows
    }
    matrix = np.asarray(
        [
            [1.0 if lookup[(candidate_id, scenario_id)] else 0.0 for scenario_id in scenario_ids]
            for candidate_id in candidate_ids
        ],
        dtype=float,
    )
    figure_width = max(11.0, 0.9 * len(scenario_ids))
    figure, axis = plt.subplots(figsize=(figure_width, 5.5))
    image = axis.imshow(matrix, vmin=0.0, vmax=1.0, aspect="auto")
    axis.set_xticks(range(len(scenario_ids)), labels=scenario_ids, rotation=40, ha="right")
    axis.set_yticks(range(len(candidate_ids)), labels=[str(value) for value in candidate_ids])
    axis.set_xlabel("One-factor-at-a-time operating condition")
    axis.set_ylabel("ENC route candidate")
    axis.set_title("Continuous MMG route-following robustness matrix")
    for row_index in range(matrix.shape[0]):
        for column_index in range(matrix.shape[1]):
            axis.text(
                column_index,
                row_index,
                "PASS" if matrix[row_index, column_index] else "FAIL",
                ha="center",
                va="center",
                fontsize=7,
            )
    figure.colorbar(image, ax=axis, ticks=[0.0, 1.0], label="Feasible (1) / infeasible (0)")
    figure.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=170)
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enc-output-dir", type=Path, default=Path("results/enc_route_smoke"))
    parser.add_argument("--output-dir", type=Path, default=Path("results/mmg_route_robustness"))
    parser.add_argument("--preset", choices=["KVLCC2_L64"], default="KVLCC2_L64")
    parser.add_argument("--base-speed-mps", type=float, default=3.568)
    parser.add_argument("--speeds-mps", default="2.8,3.568,4.2")
    parser.add_argument("--heading-offsets-deg", default="-15,-10,0,10,15")
    parser.add_argument(
        "--controller-profiles",
        default="baseline,low_heading_gain,high_heading_gain,high_yaw_damping",
    )
    parser.add_argument("--dt-s", type=float, default=0.5)
    parser.add_argument("--max-duration-s", type=float, default=1200.0)
    parser.add_argument("--lookahead-m", type=float, default=150.0)
    parser.add_argument("--goal-radius-m", type=float, default=75.0)
    parser.add_argument("--max-cross-track-m", type=float, default=75.0)
    parser.add_argument("--max-rudder-deg", type=float, default=35.0)
    parser.add_argument("--max-rudder-rate-deg-s", type=float, default=5.14296)
    parser.add_argument("--max-yaw-rate-radps", type=float, default=0.05)
    parser.add_argument("--min-speed-mps", type=float, default=1.0)
    parser.add_argument("--max-speed-mps", type=float, default=5.5)
    parser.add_argument("--max-candidates", type=int, default=10)
    parser.add_argument(
        "--candidate-ids",
        type=_parse_candidate_ids,
        help="Optional comma-separated explicit route IDs; overrides --max-candidates",
    )
    parser.add_argument(
        "--exclude-scenario-ids",
        default="",
        help="Optional comma-separated scenario IDs to skip (e.g. duplicate nominal run)",
    )
    args = parser.parse_args()

    numeric = (
        args.base_speed_mps,
        args.dt_s,
        args.max_duration_s,
        args.lookahead_m,
        args.goal_radius_m,
        args.max_cross_track_m,
        args.max_rudder_deg,
        args.max_rudder_rate_deg_s,
        args.max_yaw_rate_radps,
        args.min_speed_mps,
        args.max_speed_mps,
    )
    if not all(math.isfinite(value) for value in numeric):
        parser.error("All numeric parameters must be finite")
    if args.dt_s <= 0 or args.max_duration_s <= 0 or args.base_speed_mps <= 0:
        parser.error("Base speed, time step and maximum duration must be positive")
    if args.min_speed_mps < 0 or args.max_speed_mps <= args.min_speed_mps:
        parser.error("Invalid speed bounds")
    if not args.min_speed_mps <= args.base_speed_mps <= args.max_speed_mps:
        parser.error("Base speed must lie within configured speed bounds")
    if args.max_candidates < 1:
        parser.error("max-candidates must be positive")

    try:
        speeds = _parse_float_list(args.speeds_mps, argument_name="--speeds-mps")
        offsets = _parse_float_list(
            args.heading_offsets_deg, argument_name="--heading-offsets-deg"
        )
        profiles = _parse_string_list(
            args.controller_profiles, argument_name="--controller-profiles"
        )
        scenarios = build_route_robustness_scenarios(
            base_speed_mps=args.base_speed_mps,
            speed_values_mps=speeds,
            heading_offsets_deg=offsets,
            controller_profile_names=profiles,
        )
        excluded_items = [
            item.strip()
            for item in args.exclude_scenario_ids.split(",")
            if item.strip()
        ]
        excluded_scenario_ids = set(excluded_items)
        if len(excluded_scenario_ids) != len(excluded_items):
            parser.error("--exclude-scenario-ids must not contain duplicates")
        scenarios = _filter_scenarios(scenarios, excluded_scenario_ids)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))

    for scenario in scenarios:
        if not args.min_speed_mps <= scenario.speed_mps <= args.max_speed_mps:
            parser.error(
                f"Scenario {scenario.scenario_id} speed {scenario.speed_mps} "
                "lies outside configured speed bounds"
            )

    repo_root = Path(__file__).resolve().parents[1]
    single_run_script = repo_root / "scripts" / "run_mmg_route_feasibility.py"
    enc_dir = args.enc_output_dir.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()
    for required in (
        enc_dir / "route_points.csv",
        enc_dir / "metadata.json",
        enc_dir / "navigable_water_enu.wkb",
    ):
        if not required.is_file():
            parser.error(f"Required ENC route artifact is missing: {required}")
    if not single_run_script.is_file():
        parser.error(f"Single-scenario MMG runner is missing: {single_run_script}")

    available_candidate_ids = {
        int(row["candidate_id"]) for row in _read_csv(enc_dir / "route_points.csv")
    }
    if args.candidate_ids is not None:
        missing_candidate_ids = set(args.candidate_ids) - available_candidate_ids
        if missing_candidate_ids:
            parser.error(
                f"Requested candidate IDs are absent from ENC route points: "
                f"{sorted(missing_candidate_ids)}"
            )
        expected_candidate_ids: set[int] | None = set(args.candidate_ids)
    else:
        expected_candidate_ids = None

    output_dir.mkdir(parents=True, exist_ok=True)
    combined_rows: list[dict[str, Any]] = []
    trajectory_index: list[dict[str, Any]] = []
    scenario_metadata: list[dict[str, Any]] = []

    for scenario in scenarios:
        scenario_dir = output_dir / scenario.scenario_id
        command = [
            sys.executable,
            str(single_run_script),
            "--enc-output-dir",
            str(enc_dir),
            "--output-dir",
            str(scenario_dir),
            "--preset",
            args.preset,
            "--speed-mps",
            str(scenario.speed_mps),
            "--initial-heading-offset-deg",
            str(scenario.initial_heading_offset_deg),
            "--heading-kp",
            str(scenario.heading_kp),
            "--yaw-rate-kd",
            str(scenario.yaw_rate_kd),
            "--dt-s",
            str(args.dt_s),
            "--max-duration-s",
            str(args.max_duration_s),
            "--lookahead-m",
            str(args.lookahead_m),
            "--goal-radius-m",
            str(args.goal_radius_m),
            "--max-cross-track-m",
            str(args.max_cross_track_m),
            "--max-rudder-deg",
            str(args.max_rudder_deg),
            "--max-rudder-rate-deg-s",
            str(args.max_rudder_rate_deg_s),
            "--max-yaw-rate-radps",
            str(args.max_yaw_rate_radps),
            "--min-speed-mps",
            str(args.min_speed_mps),
            "--max-speed-mps",
            str(args.max_speed_mps),
        ]
        if args.candidate_ids is not None:
            command.extend(["--candidate-ids", ",".join(map(str, args.candidate_ids))])
        else:
            command.extend(["--max-candidates", str(args.max_candidates)])
        print(f"RUN scenario={scenario.scenario_id} parameters={scenario.to_dict()}", flush=True)
        subprocess.run(command, cwd=repo_root, check=True)

        result_path = scenario_dir / "route_feasibility.csv"
        metadata_path = scenario_dir / "metadata.json"
        trajectory_path = scenario_dir / "mmg_trajectory_points.csv"
        if not result_path.is_file() or not metadata_path.is_file():
            raise RuntimeError(f"Scenario {scenario.scenario_id} did not write expected outputs")
        scenario_results = _read_csv(result_path)
        if not scenario_results:
            raise RuntimeError(f"Scenario {scenario.scenario_id} returned no candidate results")
        scenario_candidate_ids = {int(row["candidate_id"]) for row in scenario_results}
        if expected_candidate_ids is None:
            expected_candidate_ids = scenario_candidate_ids
        elif scenario_candidate_ids != expected_candidate_ids:
            raise RuntimeError(
                f"Scenario {scenario.scenario_id} returned candidate IDs "
                f"{sorted(scenario_candidate_ids)}; expected {sorted(expected_candidate_ids)}"
            )

        for row in scenario_results:
            enriched: dict[str, Any] = {
                "scenario_id": scenario.scenario_id,
                "scenario_type": scenario.scenario_type,
                "speed_mps": scenario.speed_mps,
                "initial_heading_offset_deg": scenario.initial_heading_offset_deg,
                "heading_kp": scenario.heading_kp,
                "yaw_rate_kd": scenario.yaw_rate_kd,
            }
            for key, value in row.items():
                if key == "feasible" or key == "reached_goal":
                    enriched[key] = value.strip().lower() == "true"
                elif key == "candidate_id" or key == "trajectory_points":
                    enriched[key] = int(value)
                elif not str(value).strip():
                    enriched[key] = None
                else:
                    try:
                        enriched[key] = float(value)
                    except ValueError:
                        enriched[key] = value
            combined_rows.append(enriched)

        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        scenario_metadata.append(
            {
                **scenario.to_dict(),
                "initial_heading_enu_rad": metadata["initial_heading_enu_rad"],
                "candidate_count": len(scenario_results),
                "feasible_count": sum(row["feasible"].strip().lower() == "true" for row in scenario_results),
            }
        )
        trajectory_index.append(
            {
                "scenario_id": scenario.scenario_id,
                "trajectory_csv": str(trajectory_path.relative_to(output_dir))
                if trajectory_path.is_file()
                else "",
                "geojson": str((scenario_dir / "mmg_trajectories.geojson").relative_to(output_dir)),
                "metadata_json": str(metadata_path.relative_to(output_dir)),
                "plot_png": str((scenario_dir / "mmg_route_feasibility.png").relative_to(output_dir)),
            }
        )

    if not combined_rows:
        raise RuntimeError("Robustness campaign produced no results")
    by_scenario = _summarize_by_scenario(combined_rows, scenarios)
    by_candidate = _summarize_by_candidate(combined_rows, scenarios)
    _write_csv(output_dir / "robustness_summary.csv", combined_rows)
    _write_csv(output_dir / "robustness_by_scenario.csv", by_scenario)
    _write_csv(output_dir / "robustness_by_candidate.csv", by_candidate)
    _write_csv(output_dir / "trajectory_index.csv", trajectory_index)
    _plot_pass_matrix(output_dir / "robustness_pass_matrix.png", combined_rows, scenarios)

    overall_feasible = sum(bool(row["feasible"]) for row in combined_rows)
    total_runs = len(combined_rows)
    metadata: dict[str, Any] = {
        "status": "completed",
        "campaign_design": "one-factor-at-a-time; no Cartesian cross-product",
        "preset": args.preset,
        "model": "pymaneuvering 2.0.1 real MMG pstep",
        "base_speed_mps": args.base_speed_mps,
        "time_step_s": args.dt_s,
        "max_duration_s": args.max_duration_s,
        "lookahead_m": args.lookahead_m,
        "goal_radius_m": args.goal_radius_m,
        "hard_limits": {
            "max_rudder_deg": args.max_rudder_deg,
            "max_rudder_rate_deg_s": args.max_rudder_rate_deg_s,
            "max_yaw_rate_radps": args.max_yaw_rate_radps,
            "min_speed_mps": args.min_speed_mps,
            "max_speed_mps": args.max_speed_mps,
            "max_cross_track_m": args.max_cross_track_m,
        },
        "scenario_count": len(scenarios),
        "excluded_scenario_ids": sorted(excluded_scenario_ids),
        "candidate_count": len({int(row["candidate_id"]) for row in combined_rows}),
        "simulation_count": total_runs,
        "feasible_simulation_count": overall_feasible,
        "infeasible_simulation_count": total_runs - overall_feasible,
        "overall_pass_rate": overall_feasible / total_runs,
        "robust_candidates_across_all_scenarios": sum(
            bool(row["robust_across_all_scenarios"]) for row in by_candidate
        ),
        "scenarios": scenario_metadata,
        "scope_notes": [
            "Each sensitivity dimension is varied independently around one nominal condition.",
            "No random perturbations are applied; these are deterministic parameter sensitivity cases.",
            "Signed clearance uses the already-buffered safe-water geometry; no additional hull buffer is applied.",
            "Geometry metrics cover only the recorded centreline up to termination; they are not a continuous MMG curve or oriented swept-hull check.",
            "The chart, KVLCC2_L64 model and static obstacle geometry are unchanged between cases.",
            "This campaign does not include target-ship traffic, COLREGs, wind/current, tide, squat or dynamic UKC.",
            "The rudder slew limiter is a command-rate constraint, not an identified physical actuator model.",
            "Results are benchmark software evidence, not thesis target-vessel physical validation or a navigation safety certificate.",
        ],
    }
    (output_dir / "robustness_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    summary = {
        "status": "completed",
        "scenario_count": len(scenarios),
        "candidate_count": metadata["candidate_count"],
        "simulation_count": total_runs,
        "feasible_simulation_count": overall_feasible,
        "infeasible_simulation_count": total_runs - overall_feasible,
        "overall_pass_rate": metadata["overall_pass_rate"],
        "robust_candidates_across_all_scenarios": metadata[
            "robust_candidates_across_all_scenarios"
        ],
        "output_dir": str(output_dir),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
