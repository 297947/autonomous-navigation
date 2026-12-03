"""Aggregate per-route robustness evidence across multiple OFAT campaigns."""

from __future__ import annotations

import argparse
import csv
import json
from collections import Counter
from pathlib import Path
from typing import Any

from shipnav.experiments.robustness_summary import (
    load_robustness_campaigns,
    summarize_robustness_candidates,
    summarize_robustness_scenarios,
)


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _plot_pass_matrix(
    path: Path,
    rows: list[dict[str, Any]],
    scenario_keys: list[str],
    candidate_ids: list[int],
) -> None:
    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt
    import numpy as np

    lookup = {
        (int(row["candidate_id"]), str(row["scenario_key"])): bool(row["feasible"])
        for row in rows
    }
    matrix = np.asarray(
        [
            [
                1.0 if lookup[(candidate_id, scenario_key)] else 0.0
                for scenario_key in scenario_keys
            ]
            for candidate_id in candidate_ids
        ],
        dtype=float,
    )
    figure, axis = plt.subplots(figsize=(max(12.0, 0.75 * len(scenario_keys)), 5.5))
    image = axis.imshow(matrix, vmin=0.0, vmax=1.0, aspect="auto")
    axis.set_xticks(
        range(len(scenario_keys)),
        labels=scenario_keys,
        rotation=45,
        ha="right",
    )
    axis.set_yticks(range(len(candidate_ids)), labels=[str(value) for value in candidate_ids])
    axis.set_xlabel("Campaign / operating condition")
    axis.set_ylabel("ENC route candidate")
    axis.set_title("Combined MMG route-robustness pass matrix")
    for row_index in range(matrix.shape[0]):
        for column_index in range(matrix.shape[1]):
            axis.text(
                column_index,
                row_index,
                "PASS" if matrix[row_index, column_index] else "FAIL",
                ha="center",
                va="center",
                fontsize=6,
            )
    figure.colorbar(image, ax=axis, ticks=[0.0, 1.0], label="Feasible (1) / infeasible (0)")
    figure.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=170)
    plt.close(figure)


def _condition_key(row: dict[str, Any], *, include_duration: bool) -> tuple[Any, ...]:
    key = (
        float(row["speed_mps"]),
        float(row["initial_heading_offset_deg"]),
        float(row["heading_kp"]),
        float(row["yaw_rate_kd"]),
        float(row["time_step_s"] or 0.0),
    )
    if include_duration:
        key += (float(row["max_duration_s"] or 0.0),)
    return key


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--campaign-dirs",
        nargs="+",
        required=True,
        type=Path,
        help="Directories containing robustness_summary.csv from separate campaigns",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results/mmg_route_robustness_combined"),
    )
    args = parser.parse_args()

    try:
        rows, scenario_keys, candidate_ids = load_robustness_campaigns(
            args.campaign_dirs
        )
        candidate_summary = summarize_robustness_candidates(
            rows,
            candidate_ids,
            expected_scenario_count=len(scenario_keys),
        )
        scenario_summary = summarize_robustness_scenarios(
            rows,
            scenario_keys,
            candidate_count=len(candidate_ids),
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "combined_robustness_summary.csv", rows)
    _write_csv(output_dir / "combined_robustness_by_candidate.csv", candidate_summary)
    _write_csv(output_dir / "combined_robustness_by_scenario.csv", scenario_summary)
    _plot_pass_matrix(
        output_dir / "combined_robustness_pass_matrix.png",
        rows,
        scenario_keys,
        candidate_ids,
    )

    feasible_count = sum(bool(row["feasible"]) for row in rows)
    simulation_count = len(rows)
    scenario_id_counts = Counter(str(row["scenario_id"]) for row in scenario_summary)
    parameter_conditions = Counter(
        _condition_key(row, include_duration=False) for row in scenario_summary
    )
    run_configurations = Counter(
        _condition_key(row, include_duration=True) for row in scenario_summary
    )
    exact_duplicate_configurations = [
        {
            "speed_mps": key[0],
            "initial_heading_offset_deg": key[1],
            "heading_kp": key[2],
            "yaw_rate_kd": key[3],
            "time_step_s": key[4],
            "max_duration_s": key[5],
            "occurrences": count,
        }
        for key, count in run_configurations.items()
        if count > 1
    ]
    failure_reasons = Counter(
        str(row["failure_reason"])
        for row in rows
        if not bool(row["feasible"]) and str(row["failure_reason"])
    )
    geometry_rows = [row for row in rows if row["geometry_metrics_available"]]
    metadata = {
        "status": "completed",
        "operation": "offline_campaign_aggregation",
        "campaign_design": "separate deterministic OFAT campaigns; no cross-product",
        "campaigns": [Path(path).name for path in args.campaign_dirs],
        "candidate_count": len(candidate_ids),
        "scenario_count": len(scenario_keys),
        "simulation_count": simulation_count,
        "feasible_simulation_count": feasible_count,
        "infeasible_simulation_count": simulation_count - feasible_count,
        "overall_pass_rate": feasible_count / simulation_count,
        "failure_reason_counts": dict(sorted(failure_reasons.items())),
        "robust_candidates_across_all_scenarios": sum(
            bool(row["robust_across_all_scenarios"]) for row in candidate_summary
        ),
        "geometry_metrics_available_simulations": len(geometry_rows),
        "geometry_metrics_missing_simulations": simulation_count - len(geometry_rows),
        "geometry_metrics_summary": {
            "minimum_signed_buffer_clearance_m": min(
                float(row["min_signed_buffer_clearance_m"]) for row in geometry_rows
            ) if geometry_rows else None,
            "maximum_outside_excursion_depth_m": max(
                float(row["max_outside_excursion_depth_m"] or 0.0)
                for row in geometry_rows
            ) if geometry_rows else None,
            "total_unsafe_segment_length_m": sum(
                float(row["total_unsafe_segment_length_m"] or 0.0)
                for row in geometry_rows
            ),
            "unsafe_segment_count": sum(
                int(row["unsafe_segment_count"] or 0) for row in geometry_rows
            ),
            "unsafe_duration_s": sum(
                float(row["unsafe_duration_s"] or 0.0) for row in geometry_rows
            ),
        },
        "condition_deduplication": {
            "unique_parameter_condition_count": len(parameter_conditions),
            "unique_run_configuration_count": len(run_configurations),
            "exact_duplicate_run_configuration_occurrences": (
                len(scenario_summary) - len(run_configurations)
            ),
            "scenario_id_occurrences": dict(sorted(scenario_id_counts.items())),
            "repeated_scenario_ids": {
                key: count for key, count in sorted(scenario_id_counts.items()) if count > 1
            },
            "exact_duplicate_configurations": exact_duplicate_configurations,
            "interpretation": (
                "Campaign/scenario rows are retained for provenance. Repeated parameter "
                "settings and nominal baselines are not independent random samples; "
                "the pooled pass rate is descriptive only. Maximum-duration differences "
                "are retained as distinct run configurations."
            ),
        },
        "interpretation_note": (
            "The pooled pass rate is a descriptive summary of deterministic OFAT "
            "campaign outcomes, not an estimated probability of real-vessel success. "
            "Repeated parameter settings are retained and explicitly identified."
        ),
    }
    (output_dir / "combined_robustness_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(metadata, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
