"""Run a small candidate-specific heading-offset × heading-gain MMG interaction study.

Every (initial heading offset, Kp) pair must be absent from the completed OFAT
axes: heading offsets are non-zero and Kp differs from the 0.8 baseline.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
import sys
from collections import Counter
from pathlib import Path
from typing import Any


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
    if len(parsed) != len(set(parsed)):
        raise argparse.ArgumentTypeError(f"{argument_name} must not contain duplicates")
    return parsed


def _parse_int_list(value: str, *, argument_name: str) -> list[int]:
    try:
        parsed = [int(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"{argument_name} must be a comma-separated list of integers"
        ) from exc
    if not parsed or any(item < 1 for item in parsed):
        raise argparse.ArgumentTypeError(
            f"{argument_name} must contain positive integer IDs"
        )
    if len(parsed) != len(set(parsed)):
        raise argparse.ArgumentTypeError(f"{argument_name} must not contain duplicates")
    return parsed


def _slug(value: float) -> str:
    return f"{value:.6g}".replace("-", "m").replace(".", "p")


def _build_interaction_combinations(
    heading_offsets: list[float], heading_gains: list[float]
) -> list[tuple[float, float, str]]:
    if any(abs(value) <= 1e-9 for value in heading_offsets):
        raise ValueError("interaction study excludes zero-heading OFAT points")
    if any(abs(value - 0.8) <= 1e-9 for value in heading_gains):
        raise ValueError("interaction study excludes baseline-Kp OFAT points")
    combinations = [
        (heading, kp, f"heading_{_slug(heading)}_kp_{_slug(kp)}")
        for heading in heading_offsets
        for kp in heading_gains
    ]
    scenario_ids = [item[2] for item in combinations]
    if len(scenario_ids) != len(set(scenario_ids)):
        raise ValueError("scenario ID collision in heading/Kp interaction matrix")
    return combinations


def _parse_interaction_pairs(value: str) -> list[tuple[float, float, str]]:
    """Parse a sparse list of explicit heading:Kp pairs without adding a Cartesian product."""
    pairs: list[tuple[float, float, str]] = []
    seen: set[tuple[float, float]] = set()
    try:
        tokens = [item.strip() for item in value.split(",") if item.strip()]
        for token in tokens:
            parts = token.split(":")
            if len(parts) != 2:
                raise ValueError(f"invalid pair {token!r}; expected heading_deg:Kp")
            heading, kp = (float(part.strip()) for part in parts)
            if not math.isfinite(heading) or not math.isfinite(kp):
                raise ValueError(f"pair {token!r} must contain finite values")
            if abs(heading) <= 1e-9:
                raise ValueError("explicit interaction pairs exclude zero-heading OFAT points")
            if abs(kp - 0.8) <= 1e-9:
                raise ValueError("explicit interaction pairs exclude baseline-Kp OFAT points")
            if not -180.0 <= heading <= 180.0 or kp < 0.0:
                raise ValueError(f"pair {token!r} is outside valid heading/Kp bounds")
            key = (heading, kp)
            if key in seen:
                raise ValueError(f"duplicate interaction pair {token!r}")
            seen.add(key)
            pairs.append((heading, kp, f"heading_{_slug(heading)}_kp_{_slug(kp)}"))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc
    if not pairs:
        raise argparse.ArgumentTypeError("--interaction-pairs must contain at least one heading:Kp pair")
    scenario_ids = [item[2] for item in pairs]
    if len(scenario_ids) != len(set(scenario_ids)):
        raise argparse.ArgumentTypeError("scenario ID collision in explicit interaction pairs")
    return pairs


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _summarize_by_candidate(
    rows: list[dict[str, Any]],
    candidate_ids: list[int],
    cross_track_limit_m: float,
) -> list[dict[str, Any]]:
    output: list[dict[str, Any]] = []
    for candidate_id in candidate_ids:
        selected = [row for row in rows if int(row["candidate_id"]) == candidate_id]
        feasible = sum(bool(row["feasible"]) for row in selected)
        failures = Counter(
            str(row["failure_reason"]) for row in selected if not bool(row["feasible"])
        )
        output.append(
            {
                "candidate_id": candidate_id,
                "scenario_count": len(selected),
                "feasible_count": feasible,
                "pass_rate": feasible / len(selected),
                "failure_reasons_json": json.dumps(
                    dict(sorted(failures.items())), ensure_ascii=False
                ),
                "max_cross_track_m": max(float(row["max_cross_track_m"]) for row in selected),
                "minimum_signed_buffer_clearance_m": min(
                    float(row["min_signed_buffer_clearance_m"]) for row in selected
                ),
                "maximum_outside_excursion_depth_m": max(
                    float(row["max_outside_excursion_depth_m"]) for row in selected
                ),
                "maximum_unsafe_segment_length_m": max(
                    float(row["total_unsafe_segment_length_m"]) for row in selected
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
                "cross_track_limit_exceeded_scenarios": json.dumps(
                    sorted(
                        str(row["scenario_id"])
                        for row in selected
                        if float(row["max_cross_track_m"]) > cross_track_limit_m
                    ),
                    ensure_ascii=False,
                ),
            }
        )
    return output


def _summarize_by_scenario(
    rows: list[dict[str, Any]], scenario_ids: list[str]
) -> list[dict[str, Any]]:
    output: list[dict[str, Any]] = []
    for scenario_id in scenario_ids:
        selected = [row for row in rows if row["scenario_id"] == scenario_id]
        feasible = sum(bool(row["feasible"]) for row in selected)
        failures = Counter(
            str(row["failure_reason"]) for row in selected if not bool(row["feasible"])
        )
        output.append(
            {
                "scenario_id": scenario_id,
                "initial_heading_offset_deg": selected[0]["initial_heading_offset_deg"],
                "heading_kp": selected[0]["heading_kp"],
                "candidate_count": len(selected),
                "feasible_count": feasible,
                "pass_rate": feasible / len(selected),
                "failure_reasons_json": json.dumps(
                    dict(sorted(failures.items())), ensure_ascii=False
                ),
                "max_cross_track_m": max(float(row["max_cross_track_m"]) for row in selected),
                "minimum_signed_buffer_clearance_m": min(
                    float(row["min_signed_buffer_clearance_m"]) for row in selected
                ),
                "maximum_outside_excursion_depth_m": max(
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
            }
        )
    return output


def _plot_pass_matrix(path: Path, rows: list[dict[str, Any]], candidate_ids: list[int], scenario_ids: list[str]) -> None:
    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt
    import numpy as np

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
    figure, axis = plt.subplots(figsize=(max(12.0, 0.8 * len(scenario_ids)), 4.5))
    image = axis.imshow(matrix, vmin=0.0, vmax=1.0, aspect="auto")
    axis.set_xticks(range(len(scenario_ids)), labels=scenario_ids, rotation=55, ha="right")
    axis.set_yticks(range(len(candidate_ids)), labels=[str(value) for value in candidate_ids])
    axis.set_xlabel("Combined heading-offset × Kp condition")
    axis.set_ylabel("ENC route candidate")
    axis.set_title("MMG heading/controller interaction pass matrix")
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
    parser.add_argument("--output-dir", type=Path, default=Path("results/mmg_route_interaction_study"))
    parser.add_argument("--preset", choices=["KVLCC2_L64"], default="KVLCC2_L64")
    parser.add_argument("--candidate-ids", default="2,3")
    parser.add_argument("--heading-offsets-deg", default="-12.5,-13.5,-14,-14.5")
    parser.add_argument("--heading-kp-values", default="0.68,0.69,0.78,0.79")
    parser.add_argument(
        "--interaction-pairs",
        help="Optional sparse list of heading_deg:Kp pairs; when supplied, no Cartesian product is formed",
    )
    parser.add_argument("--base-speed-mps", type=float, default=3.568)
    parser.add_argument("--yaw-rate-kd", type=float, default=1.5)
    parser.add_argument("--dt-s", type=float, default=0.5)
    parser.add_argument("--max-duration-s", type=float, default=1500.0)
    parser.add_argument("--lookahead-m", type=float, default=150.0)
    parser.add_argument("--goal-radius-m", type=float, default=75.0)
    parser.add_argument("--max-cross-track-m", type=float, default=75.0)
    parser.add_argument("--max-rudder-deg", type=float, default=35.0)
    parser.add_argument("--max-rudder-rate-deg-s", type=float, default=5.14296)
    parser.add_argument("--max-yaw-rate-radps", type=float, default=0.05)
    parser.add_argument("--min-speed-mps", type=float, default=1.0)
    parser.add_argument("--max-speed-mps", type=float, default=5.5)
    args = parser.parse_args()

    try:
        candidate_ids = _parse_int_list(args.candidate_ids, argument_name="--candidate-ids")
        if args.interaction_pairs:
            combinations = _parse_interaction_pairs(args.interaction_pairs)
            heading_offsets = sorted({item[0] for item in combinations})
            heading_gains = sorted({item[1] for item in combinations})
        else:
            heading_offsets = _parse_float_list(
                args.heading_offsets_deg, argument_name="--heading-offsets-deg"
            )
            heading_gains = _parse_float_list(
                args.heading_kp_values, argument_name="--heading-kp-values"
            )
            combinations = _build_interaction_combinations(heading_offsets, heading_gains)
    except argparse.ArgumentTypeError as exc:
        parser.error(str(exc))

    numeric = (
        args.base_speed_mps,
        args.yaw_rate_kd,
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
        parser.error("all numeric settings must be finite")
    if args.base_speed_mps <= 0 or args.dt_s <= 0 or args.max_duration_s <= 0:
        parser.error("base speed, time step and maximum duration must be positive")
    if args.min_speed_mps < 0 or args.max_speed_mps <= args.min_speed_mps:
        parser.error("invalid speed bounds")
    if not args.min_speed_mps <= args.base_speed_mps <= args.max_speed_mps:
        parser.error("base speed must lie within configured speed bounds")
    if any(not -180.0 <= value <= 180.0 for value in heading_offsets):
        parser.error("heading offsets must lie within [-180, 180] degrees")
    if any(value < 0 for value in heading_gains):
        parser.error("heading Kp values must be non-negative")

    repo_root = Path(__file__).resolve().parents[1]
    single_run_script = repo_root / "scripts" / "run_mmg_route_feasibility.py"
    enc_dir = args.enc_output_dir.expanduser().resolve()
    for required in (
        enc_dir / "route_points.csv",
        enc_dir / "metadata.json",
        enc_dir / "navigable_water_enu.wkb",
    ):
        if not required.is_file():
            parser.error(f"required ENC route artifact is missing: {required}")
    if not single_run_script.is_file():
        parser.error(f"single-scenario MMG runner is missing: {single_run_script}")

    route_ids = {
        int(row["candidate_id"])
        for row in _read_csv(enc_dir / "route_points.csv")
    }
    missing = set(candidate_ids) - route_ids
    if missing:
        parser.error(f"candidate IDs are absent from ENC route points: {sorted(missing)}")

    scenario_ids = [item[2] for item in combinations]

    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    all_rows: list[dict[str, Any]] = []
    scenario_metadata: list[dict[str, Any]] = []

    for heading, kp, scenario_id in combinations:
        scenario_dir = output_dir / scenario_id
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
            str(args.base_speed_mps),
            "--initial-heading-offset-deg",
            str(heading),
            "--heading-kp",
            str(kp),
            "--yaw-rate-kd",
            str(args.yaw_rate_kd),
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
            "--candidate-ids",
            ",".join(map(str, candidate_ids)),
        ]
        print(
            f"RUN interaction={scenario_id} candidates={candidate_ids} "
            f"heading_offset_deg={heading} heading_kp={kp}",
            flush=True,
        )
        subprocess.run(command, cwd=repo_root, check=True)

        result_path = scenario_dir / "route_feasibility.csv"
        metadata_path = scenario_dir / "metadata.json"
        if not result_path.is_file() or not metadata_path.is_file():
            raise RuntimeError(f"interaction scenario {scenario_id} did not write expected outputs")
        scenario_results = _read_csv(result_path)
        if {int(row["candidate_id"]) for row in scenario_results} != set(candidate_ids):
            raise RuntimeError(f"interaction scenario {scenario_id} returned unexpected candidate IDs")

        for row in scenario_results:
            enriched: dict[str, Any] = {
                "scenario_id": scenario_id,
                "scenario_type": (
                    "explicit_heading_kp_pair"
                    if args.interaction_pairs
                    else "heading_offset_x_heading_kp"
                ),
                "initial_heading_offset_deg": heading,
                "heading_kp": kp,
                "candidate_id": int(row["candidate_id"]),
            }
            for key, value in row.items():
                if key in {"candidate_id", "trajectory_points", "unsafe_segment_count", "trajectory_interval_count"}:
                    enriched[key] = int(value) if str(value).strip() else 0
                elif key in {"feasible", "reached_goal"}:
                    enriched[key] = str(value).strip().lower() == "true"
                elif not str(value).strip():
                    enriched[key] = None
                else:
                    try:
                        enriched[key] = float(value)
                    except ValueError:
                        enriched[key] = value
            all_rows.append(enriched)

        run_metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        scenario_metadata.append(
            {
                "scenario_id": scenario_id,
                "initial_heading_offset_deg": heading,
                "heading_kp": kp,
                "candidate_ids": candidate_ids,
                "candidate_count": len(scenario_results),
                "feasible_count": sum(row["feasible"].strip().lower() == "true" for row in scenario_results),
                "time_step_s": run_metadata["time_step_s"],
                "max_duration_s": run_metadata["max_duration_s"],
            }
        )

    if not all_rows:
        raise RuntimeError("interaction study produced no simulation results")
    candidate_summary = _summarize_by_candidate(
        all_rows, candidate_ids, args.max_cross_track_m
    )
    scenario_summary = _summarize_by_scenario(all_rows, scenario_ids)
    _write_csv(output_dir / "interaction_summary.csv", all_rows)
    _write_csv(output_dir / "interaction_by_candidate.csv", candidate_summary)
    _write_csv(output_dir / "interaction_by_scenario.csv", scenario_summary)
    _plot_pass_matrix(
        output_dir / "interaction_pass_matrix.png",
        all_rows,
        candidate_ids,
        scenario_ids,
    )

    feasible_count = sum(bool(row["feasible"]) for row in all_rows)
    failure_reasons = Counter(
        str(row["failure_reason"])
        for row in all_rows
        if not bool(row["feasible"]) and str(row["failure_reason"])
    )
    metadata = {
        "status": "completed",
        "study_design": (
            "candidate-specific sparse explicit initial-heading-offset × heading-Kp pairs"
            if args.interaction_pairs
            else "candidate-specific combined initial-heading-offset × heading-Kp matrix"
        ),
        "combination_mode": "explicit_pairs" if args.interaction_pairs else "cartesian_grid",
        "tested_pairs": [
            {"initial_heading_offset_deg": heading, "heading_kp": kp}
            for heading, kp, _scenario_id in combinations
        ],
        "model": "pymaneuvering 2.0.1 real MMG pstep",
        "preset": args.preset,
        "base_speed_mps": args.base_speed_mps,
        "yaw_rate_kd": args.yaw_rate_kd,
        "time_step_s": args.dt_s,
        "max_duration_s": args.max_duration_s,
        "lookahead_m": args.lookahead_m,
        "goal_radius_m": args.goal_radius_m,
        "max_cross_track_m": args.max_cross_track_m,
        "candidate_ids": candidate_ids,
        "heading_offsets_deg": heading_offsets,
        "heading_kp_values": heading_gains,
        "scenario_count": len(combinations),
        "simulations_per_scenario": len(candidate_ids),
        "simulation_count": len(all_rows),
        "feasible_simulation_count": feasible_count,
        "infeasible_simulation_count": len(all_rows) - feasible_count,
        "overall_pass_rate": feasible_count / len(all_rows),
        "failure_reason_counts": dict(sorted(failure_reasons.items())),
        "exact_ofat_pair_overlap_count": 0,
        "ofat_exclusion_rule": (
            "Every tested pair uses a non-zero initial-heading offset and a non-baseline "
            "Kp (Kp != 0.8); the individual heading and Kp axes were tested previously, "
            "but these combined parameter pairs were not."
        ),
        "scope_notes": [
            "This is a deterministic interaction study, not a Monte Carlo or stochastic sea-state study.",
            "Only candidates 2 and 3 are simulated; candidate 1 remains an archived OFAT comparator and is not rerun.",
            "The original ENC safe-water WKB already includes the hull-clearance buffer; no second hull buffer is applied.",
            "Geometry metrics describe the recorded piecewise-linear centreline up to simulation termination.",
            "Results remain KVLCC2_L64 benchmark evidence, not target-vessel physical validation or a navigation safety certificate.",
        ],
        "scenarios": scenario_metadata,
    }
    (output_dir / "interaction_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(metadata, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
