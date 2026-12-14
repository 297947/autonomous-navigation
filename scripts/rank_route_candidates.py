"""Rank ENC route candidates by Pareto fronts across speed and robustness metrics."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any

from shipnav.experiments.route_ranking import (
    RouteCandidateMetrics,
    rank_route_candidates,
)


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write empty CSV: {path}")
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _finite(row: dict[str, str], key: str) -> float:
    value = float(row[key])
    if not math.isfinite(value):
        raise ValueError(f"non-finite value for {key}")
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed-plan-summary", type=Path, default=Path("results/speed_planning/speed_plan_summary.csv"))
    parser.add_argument("--robustness-candidate-csv", type=Path, default=Path("results/mmg_route_robustness_combined/combined_robustness_by_candidate.csv"))
    parser.add_argument("--route-candidates-csv", type=Path, default=Path("results/enc_route_smoke/route_candidates.csv"))
    parser.add_argument("--objective", choices=["time", "balanced", "energy"], default="balanced")
    parser.add_argument("--cross-track-limit-m", type=float, default=75.0)
    parser.add_argument("--output-dir", type=Path, default=Path("results/route_ranking"))
    args = parser.parse_args()

    if not math.isfinite(args.cross_track_limit_m) or args.cross_track_limit_m <= 0:
        parser.error("cross-track-limit-m must be finite and positive")
    input_paths = [
        args.speed_plan_summary.expanduser().resolve(),
        args.robustness_candidate_csv.expanduser().resolve(),
        args.route_candidates_csv.expanduser().resolve(),
    ]
    for path in input_paths:
        if not path.is_file():
            parser.error(f"required input CSV does not exist: {path}")

    speed_rows = [
        row
        for row in _read_csv(input_paths[0])
        if row["objective"] == args.objective
    ]
    robustness_rows = _read_csv(input_paths[1])
    route_rows = _read_csv(input_paths[2])
    speed_by_id = {int(row["candidate_id"]): row for row in speed_rows}
    robustness_by_id = {int(row["candidate_id"]): row for row in robustness_rows}
    route_by_id = {int(row["candidate_id"]): row for row in route_rows}
    if len(speed_by_id) != len(speed_rows):
        parser.error("speed-plan summary contains duplicate candidate IDs for selected objective")
    if len(robustness_by_id) != len(robustness_rows):
        parser.error("robustness summary contains duplicate candidate IDs")
    if len(route_by_id) != len(route_rows):
        parser.error("route-candidate summary contains duplicate candidate IDs")
    expected_ids = set(route_by_id)
    if set(speed_by_id) != expected_ids or set(robustness_by_id) != expected_ids:
        parser.error("route, speed-plan and robustness candidate ID sets must match")

    metrics: list[RouteCandidateMetrics] = []
    route_lengths: dict[int, float] = {}
    scenario_counts: dict[int, int] = {}
    failure_scenarios: dict[int, str] = {}
    for candidate_id in sorted(expected_ids):
        speed = speed_by_id[candidate_id]
        robustness = robustness_by_id[candidate_id]
        route = route_by_id[candidate_id]
        scenario_count = int(robustness["scenario_count"])
        geometry_count = int(robustness["geometry_metrics_scenario_count"])
        if geometry_count != scenario_count:
            parser.error(
                f"candidate {candidate_id} has geometry metrics for {geometry_count}/"
                f"{scenario_count} robustness conditions"
            )
        max_unsafe_length = _finite(robustness, "maximum_unsafe_segment_length_m")
        total_unsafe_length = _finite(robustness, "total_unsafe_segment_length_m_sum")
        max_excursion_depth = _finite(robustness, "maximum_outside_excursion_depth_m")
        unsafe_duration = _finite(robustness, "unsafe_duration_s_sum")
        unsafe_segment_count = int(robustness["unsafe_segment_count_sum"])
        signed_clearance = _finite(robustness, "minimum_signed_buffer_clearance_m")
        _finite(robustness, "minimum_in_water_clearance_m")
        water_excursion = (
            unsafe_segment_count > 0
            or total_unsafe_length > 1e-9
            or max_excursion_depth > 1e-9
            or unsafe_duration > 1e-9
            or signed_clearance < -1e-9
        )
        clearance = None if water_excursion else signed_clearance
        metrics.append(
            RouteCandidateMetrics(
                candidate_id=candidate_id,
                eta_s=_finite(speed, "eta_s"),
                relative_energy_proxy_m=_finite(
                    speed, "relative_energy_proxy_equivalent_distance_m"
                ),
                robustness_pass_rate=_finite(robustness, "pass_rate"),
                max_cross_track_m=_finite(robustness, "max_cross_track_m"),
                max_unsafe_segment_length_m=max_unsafe_length,
                total_unsafe_segment_length_m=total_unsafe_length,
                max_outside_excursion_depth_m=max_excursion_depth,
                unsafe_duration_s=unsafe_duration,
                minimum_signed_buffer_clearance_m=signed_clearance,
                graph_search_cost=_finite(route, "search_cost"),
                safe_water_clearance_m=clearance,
            )
        )
        route_lengths[candidate_id] = _finite(route, "length_m")
        scenario_counts[candidate_id] = int(robustness["scenario_count"])
        failure_scenarios[candidate_id] = robustness.get("failure_scenarios_json", "")

    robustness_condition_counts = set(scenario_counts.values())
    if len(robustness_condition_counts) != 1:
        parser.error(
            "all route candidates must use the same number of robustness run configurations"
        )
    robustness_condition_count = next(iter(robustness_condition_counts))
    ranked = list(
        rank_route_candidates(
            metrics,
            cross_track_limit_m=args.cross_track_limit_m,
        )
    )
    for row in ranked:
        candidate_id = int(row["candidate_id"])
        row["route_length_m"] = route_lengths[candidate_id]
        row["robustness_scenario_count"] = scenario_counts[candidate_id]
        row["failure_scenarios_json"] = failure_scenarios[candidate_id]

    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "route_ranking.csv", ranked)
    metadata = {
        "status": "completed",
        "objective_preference": args.objective,
        "candidate_count": len(ranked),
        "pareto_front_count": len({int(row["pareto_front"]) for row in ranked}),
        "pareto_optimal_candidate_ids": [
            int(row["candidate_id"]) for row in ranked if bool(row["is_pareto_optimal"])
        ],
        "hard_gate_accepted_candidate_ids": [
            int(row["candidate_id"]) for row in ranked if bool(row["hard_gate_accepted"])
        ],
        "hard_acceptance_gates": {
            "all_recorded_robustness_conditions_feasible": "robustness_pass_rate == 1.0",
            "maximum_cross_track_error_m": f"<= {args.cross_track_limit_m:g}",
            "no_sampled_buffered_safe_water_excursion": True,
            "interpretation": (
                "These are separate hard screening gates, not Pareto objectives or a weighted score. "
                "A candidate is accepted only when all three gates pass."
            ),
        },
        "cross_track_limit_m": args.cross_track_limit_m,
        "objective_directions": {
            "minimize": [
                "eta_s",
                "relative_energy_proxy_m",
                "max_cross_track_m",
                "maximum_unsafe_segment_length_m_per_condition",
                f"total_unsafe_segment_length_m_across_{robustness_condition_count}_run_configurations",
                "maximum_outside_excursion_depth_m",
                f"unsafe_duration_s_across_{robustness_condition_count}_run_configurations",
                "graph_search_cost",
            ],
            "maximize": [
                "robustness_pass_rate",
                "safe_water_clearance_m (only if no water excursion was observed)",
            ],
        },
        "presentation_tie_break": [
            "pareto_front ascending",
            "robustness_pass_rate descending",
            "total_unsafe_segment_length_m ascending",
            "max_outside_excursion_depth_m ascending",
            "unsafe_duration_s ascending",
            "valid safe_water_clearance_m descending",
            "eta_s ascending",
            "relative_energy_proxy_m ascending",
            "graph_search_cost ascending",
            "candidate_id ascending",
        ],
        "scope_notes": [
            "Pareto ranking preserves trade-offs and does not create an arbitrary weighted scalar score.",
            f"The robustness pass rate is based on {robustness_condition_count} matched deterministic run configurations for every route candidate.",
            "Signed clearance is positive inside, zero on the boundary and negative outside the already-buffered safe-water geometry.",
            f"A safe-water clearance objective is used only when no sampled water excursion was observed in any of the {robustness_condition_count} conditions.",
            "Outside length, excursion depth and unsafe duration are separate objectives; no weighted composite score is introduced.",
            "A Pareto front is a comparative screening result, not a navigation safety certificate.",
            "Hard acceptance gates are reported separately: all recorded conditions feasible, cross-track within limit, and no sampled buffered-safe-water excursion.",
            "The speed and energy inputs are provisional benchmark planning assumptions; the energy metric is a relative proxy, not kWh or fuel.",
        ],
    }
    (output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(9, 6))
    fronts = sorted({int(row["pareto_front"]) for row in ranked})
    for front in fronts:
        selected = [row for row in ranked if int(row["pareto_front"]) == front]
        axis.scatter(
            [float(row["eta_s"]) / 60.0 for row in selected],
            [float(row["relative_energy_proxy_m"]) for row in selected],
            label=f"Pareto front {front}",
        )
        for row in selected:
            axis.annotate(
                str(row["candidate_id"]),
                (float(row["eta_s"]) / 60.0, float(row["relative_energy_proxy_m"])),
                fontsize=8,
                xytext=(3, 3),
                textcoords="offset points",
            )
    axis.set_xlabel(f"Estimated ETA (min; {args.objective} speed preference)")
    axis.set_ylabel("Relative energy proxy (equivalent-distance m)")
    axis.set_title("Route candidate Pareto fronts: ETA, energy and robustness diagnostics")
    axis.grid(True, alpha=0.25)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_dir / "route_ranking_pareto.png", dpi=170)
    plt.close(figure)

    print(
        json.dumps(
            {
                "status": "completed",
                "candidate_count": len(ranked),
                "pareto_front_count": metadata["pareto_front_count"],
                "pareto_optimal_candidate_ids": metadata["pareto_optimal_candidate_ids"],
                "hard_gate_accepted_candidate_ids": metadata["hard_gate_accepted_candidate_ids"],
                "output_dir": str(output_dir),
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
