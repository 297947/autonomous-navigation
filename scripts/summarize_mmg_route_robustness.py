"""Aggregate per-route robustness evidence across multiple OFAT campaigns."""

from __future__ import annotations

import argparse
import csv
import json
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
    metadata = {
        "status": "completed",
        "campaign_design": "separate deterministic OFAT campaigns; no cross-product",
        "campaigns": [Path(path).name for path in args.campaign_dirs],
        "candidate_count": len(candidate_ids),
        "scenario_count": len(scenario_keys),
        "simulation_count": simulation_count,
        "feasible_simulation_count": feasible_count,
        "infeasible_simulation_count": simulation_count - feasible_count,
        "overall_pass_rate": feasible_count / simulation_count,
        "robust_candidates_across_all_scenarios": sum(
            bool(row["robust_across_all_scenarios"]) for row in candidate_summary
        ),
        "interpretation_note": (
            "Pooled pass rate is descriptive only: campaigns overlap at nominal "
            "conditions and are not a random sample of operating conditions."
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
