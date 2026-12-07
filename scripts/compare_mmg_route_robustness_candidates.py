"""Compare two route candidates on an identical deterministic MMG run matrix."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import Any

CONFIGURATION_FIELDS = (
    "speed_mps",
    "initial_heading_offset_deg",
    "heading_kp",
    "yaw_rate_kd",
    "time_step_s",
    "max_duration_s",
)

METRIC_FIELDS = (
    "simulation_time_s",
    "max_cross_track_m",
    "min_signed_buffer_clearance_m",
    "max_outside_excursion_depth_m",
    "total_unsafe_segment_length_m",
    "unsafe_segment_count",
    "unsafe_duration_s",
)


def _read_rows(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        raise FileNotFoundError(path)
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"comparison input is empty: {path}")
    return rows


def _number(row: dict[str, str], field: str) -> float:
    try:
        value = float(row[field])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"missing or invalid {field!r} in comparison row") from exc
    if not math.isfinite(value):
        raise ValueError(f"non-finite {field!r} in comparison row")
    return value


def _boolean(row: dict[str, str], field: str) -> bool:
    value = str(row.get(field, "")).strip().lower()
    if value == "true":
        return True
    if value == "false":
        return False
    raise ValueError(f"invalid boolean {field!r}: {row.get(field)!r}")


def _configuration_key(row: dict[str, str]) -> tuple[float, ...]:
    return tuple(round(_number(row, field), 9) for field in CONFIGURATION_FIELDS)


def _index_rows(
    rows: list[dict[str, str]], *, expected_candidate_id: int, source: Path
) -> dict[tuple[float, ...], dict[str, str]]:
    indexed: dict[tuple[float, ...], dict[str, str]] = {}
    for row in rows:
        try:
            candidate_id = int(row["candidate_id"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"invalid candidate_id in {source}") from exc
        if candidate_id != expected_candidate_id:
            raise ValueError(
                f"{source} contains candidate {candidate_id}; "
                f"expected candidate {expected_candidate_id}"
            )
        if not _boolean(row, "geometry_metrics_available"):
            raise ValueError(f"{source} contains a row without signed geometry metrics")
        for field in METRIC_FIELDS:
            _number(row, field)
        key = _configuration_key(row)
        if key in indexed:
            raise ValueError(
                f"{source} contains a duplicate run configuration: {key}"
            )
        indexed[key] = row
    return indexed


def _hard_gates(
    rows: list[dict[str, str]], *, cross_track_limit_m: float
) -> dict[str, bool]:
    return {
        "all_unique_run_configurations_feasible": all(
            _boolean(row, "feasible") for row in rows
        ),
        "maximum_cross_track_within_limit": max(
            _number(row, "max_cross_track_m") for row in rows
        ) <= cross_track_limit_m,
        "no_sampled_safe_water_excursion": (
            min(_number(row, "min_signed_buffer_clearance_m") for row in rows) > 0.0
            and max(_number(row, "max_outside_excursion_depth_m") for row in rows) == 0.0
            and sum(_number(row, "total_unsafe_segment_length_m") for row in rows) == 0.0
            and sum(_number(row, "unsafe_segment_count") for row in rows) == 0.0
            and sum(_number(row, "unsafe_duration_s") for row in rows) == 0.0
        ),
    }


def compare_route_candidates(
    baseline_csv: Path,
    candidate_csv: Path,
    output_dir: Path,
    *,
    baseline_candidate_id: int = 13,
    candidate_id: int = 14,
    expected_configurations: int = 26,
    cross_track_limit_m: float = 75.0,
    baseline_run_id: str = "",
    candidate_run_id: str = "",
) -> dict[str, Any]:
    """Compare candidates after strict equality checks on the full run matrix."""
    if expected_configurations < 1:
        raise ValueError("expected_configurations must be positive")
    if not math.isfinite(cross_track_limit_m) or cross_track_limit_m <= 0.0:
        raise ValueError("cross_track_limit_m must be finite and positive")

    baseline_rows = _read_rows(baseline_csv)
    candidate_rows = _read_rows(candidate_csv)
    baseline = _index_rows(
        baseline_rows,
        expected_candidate_id=baseline_candidate_id,
        source=baseline_csv,
    )
    candidate = _index_rows(
        candidate_rows,
        expected_candidate_id=candidate_id,
        source=candidate_csv,
    )

    if len(baseline) != expected_configurations:
        raise ValueError(
            f"baseline has {len(baseline)} unique configurations; "
            f"expected {expected_configurations}"
        )
    if len(candidate) != expected_configurations:
        raise ValueError(
            f"candidate has {len(candidate)} unique configurations; "
            f"expected {expected_configurations}"
        )
    if set(baseline) != set(candidate):
        missing = sorted(set(baseline) - set(candidate))
        extra = sorted(set(candidate) - set(baseline))
        raise ValueError(
            f"candidate run matrix differs from baseline; missing={missing}, extra={extra}"
        )

    comparisons: list[dict[str, Any]] = []
    for index, key in enumerate(sorted(baseline), start=1):
        base = baseline[key]
        current = candidate[key]
        row: dict[str, Any] = {
            "configuration_id": f"cfg_{index:02d}",
            **{field: _number(base, field) for field in CONFIGURATION_FIELDS},
            "baseline_scenario_key": base.get("scenario_key", ""),
            "candidate_scenario_key": current.get("scenario_key", ""),
            "baseline_feasible": _boolean(base, "feasible"),
            "candidate_feasible": _boolean(current, "feasible"),
            "baseline_failure_reason": base.get("failure_reason", ""),
            "candidate_failure_reason": current.get("failure_reason", ""),
        }
        for field in METRIC_FIELDS:
            base_value = _number(base, field)
            candidate_value = _number(current, field)
            row[f"baseline_{field}"] = base_value
            row[f"candidate_{field}"] = candidate_value
            row[f"delta_{field}"] = candidate_value - base_value
        comparisons.append(row)

    baseline_gate_results = _hard_gates(
        baseline_rows, cross_track_limit_m=cross_track_limit_m
    )
    candidate_gate_results = _hard_gates(
        candidate_rows, cross_track_limit_m=cross_track_limit_m
    )
    baseline_times = [_number(row, "simulation_time_s") for row in baseline_rows]
    candidate_times = [_number(row, "simulation_time_s") for row in candidate_rows]
    baseline_cross_track = [
        _number(row, "max_cross_track_m") for row in baseline_rows
    ]
    candidate_cross_track = [
        _number(row, "max_cross_track_m") for row in candidate_rows
    ]
    baseline_clearance = [
        _number(row, "min_signed_buffer_clearance_m") for row in baseline_rows
    ]
    candidate_clearance = [
        _number(row, "min_signed_buffer_clearance_m") for row in candidate_rows
    ]

    both_pass = sum(
        _boolean(baseline[key], "feasible") and _boolean(candidate[key], "feasible")
        for key in baseline
    )
    baseline_only_pass = sum(
        _boolean(baseline[key], "feasible") and not _boolean(candidate[key], "feasible")
        for key in baseline
    )
    candidate_only_pass = sum(
        not _boolean(baseline[key], "feasible") and _boolean(candidate[key], "feasible")
        for key in baseline
    )
    both_fail = expected_configurations - both_pass - baseline_only_pass - candidate_only_pass

    summary: dict[str, Any] = {
        "status": "completed",
        "operation": "paired_deterministic_mmg_route_comparison",
        "baseline_candidate_id": baseline_candidate_id,
        "candidate_id": candidate_id,
        "baseline_run_id": baseline_run_id or None,
        "candidate_run_id": candidate_run_id or None,
        "configuration_fields": list(CONFIGURATION_FIELDS),
        "unique_run_configuration_count": expected_configurations,
        "baseline_row_count": len(baseline_rows),
        "candidate_row_count": len(candidate_rows),
        "feasibility_transition_counts": {
            "both_pass": both_pass,
            "baseline_only_pass": baseline_only_pass,
            "candidate_only_pass": candidate_only_pass,
            "both_fail": both_fail,
        },
        "baseline": {
            "feasible_count": sum(_boolean(row, "feasible") for row in baseline_rows),
            "pass_rate": sum(_boolean(row, "feasible") for row in baseline_rows)
            / expected_configurations,
            "maximum_cross_track_m": max(baseline_cross_track),
            "minimum_signed_clearance_m": min(baseline_clearance),
            "mean_simulation_time_s": statistics.fmean(baseline_times),
            "hard_gates": baseline_gate_results,
            "hard_gate_accepted": all(baseline_gate_results.values()),
        },
        "candidate": {
            "feasible_count": sum(_boolean(row, "feasible") for row in candidate_rows),
            "pass_rate": sum(_boolean(row, "feasible") for row in candidate_rows)
            / expected_configurations,
            "maximum_cross_track_m": max(candidate_cross_track),
            "minimum_signed_clearance_m": min(candidate_clearance),
            "mean_simulation_time_s": statistics.fmean(candidate_times),
            "hard_gates": candidate_gate_results,
            "hard_gate_accepted": all(candidate_gate_results.values()),
        },
        "delta_candidate_minus_baseline": {
            "maximum_cross_track_m": max(candidate_cross_track)
            - max(baseline_cross_track),
            "minimum_signed_clearance_m": min(candidate_clearance)
            - min(baseline_clearance),
            "mean_simulation_time_s": statistics.fmean(candidate_times)
            - statistics.fmean(baseline_times),
        },
        "interpretation": (
            "Paired deterministic benchmark comparison only. These run configurations "
            "are not independent random samples and do not estimate a probability of "
            "real-vessel success. Both candidates use KVLCC2_L64 and static ENC geometry; "
            "this is not thesis target-vessel physical validation or an operational "
            "navigation-safety certificate."
        ),
    }

    output_dir.mkdir(parents=True, exist_ok=True)
    comparison_csv = output_dir / "candidate13_vs_candidate14_26_config_comparison.csv"
    with comparison_csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(comparisons[0]))
        writer.writeheader()
        writer.writerows(comparisons)
    (output_dir / "candidate13_vs_candidate14_comparison.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    report = [
        "# Candidate 13 vs Candidate 14: paired 26-configuration MMG comparison",
        "",
        f"- Candidate 13 source run: {baseline_run_id or 'not supplied'}",
        f"- Candidate 14 robustness run: {candidate_run_id or 'not supplied'}",
        f"- Matched unique configurations: {expected_configurations}",
        "- Model: pymaneuvering 2.0.1 real MMG Vessel.pstep(), KVLCC2_L64",
        "",
        "## Paired results",
        "",
        "| Metric | Candidate 13 | Candidate 14 | Candidate 14 − 13 |",
        "|---|---:|---:|---:|",
        (
            f"| Feasible configurations | {summary['baseline']['feasible_count']}/"
            f"{expected_configurations} | {summary['candidate']['feasible_count']}/"
            f"{expected_configurations} | — |"
        ),
        (
            f"| Maximum cross-track | {summary['baseline']['maximum_cross_track_m']:.3f} m | "
            f"{summary['candidate']['maximum_cross_track_m']:.3f} m | "
            f"{summary['delta_candidate_minus_baseline']['maximum_cross_track_m']:+.3f} m |"
        ),
        (
            f"| Minimum signed clearance | {summary['baseline']['minimum_signed_clearance_m']:.3f} m | "
            f"{summary['candidate']['minimum_signed_clearance_m']:.3f} m | "
            f"{summary['delta_candidate_minus_baseline']['minimum_signed_clearance_m']:+.3f} m |"
        ),
        (
            f"| Mean simulation time | {summary['baseline']['mean_simulation_time_s']:.3f} s | "
            f"{summary['candidate']['mean_simulation_time_s']:.3f} s | "
            f"{summary['delta_candidate_minus_baseline']['mean_simulation_time_s']:+.3f} s |"
        ),
        "",
        "## Hard acceptance gates",
        "",
        f"- Candidate 13: **{'PASS' if summary['baseline']['hard_gate_accepted'] else 'FAIL'}**",
        f"- Candidate 14: **{'PASS' if summary['candidate']['hard_gate_accepted'] else 'FAIL'}**",
        "",
        "Candidate 14 gate details:",
        "",
    ]
    report.extend(
        f"- {name}: {'PASS' if passed else 'FAIL'}"
        for name, passed in candidate_gate_results.items()
    )
    report.extend(
        [
            "",
            "## Paired feasibility transitions",
            "",
            f"- Both pass: {both_pass}",
            f"- Candidate 13 only passes: {baseline_only_pass}",
            f"- Candidate 14 only passes: {candidate_only_pass}",
            f"- Both fail: {both_fail}",
            "",
            "## Scope",
            "",
            summary["interpretation"],
            "",
        ]
    )
    (output_dir / "candidate13_vs_candidate14_comparison_report.md").write_text(
        "\n".join(report),
        encoding="utf-8",
    )
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-csv", type=Path, required=True)
    parser.add_argument("--candidate-csv", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--baseline-candidate-id", type=int, default=13)
    parser.add_argument("--candidate-id", type=int, default=14)
    parser.add_argument("--expected-configurations", type=int, default=26)
    parser.add_argument("--cross-track-limit-m", type=float, default=75.0)
    parser.add_argument("--baseline-run-id", default="")
    parser.add_argument("--candidate-run-id", default="")
    args = parser.parse_args()
    try:
        summary = compare_route_candidates(
            args.baseline_csv,
            args.candidate_csv,
            args.output_dir,
            baseline_candidate_id=args.baseline_candidate_id,
            candidate_id=args.candidate_id,
            expected_configurations=args.expected_configurations,
            cross_track_limit_m=args.cross_track_limit_m,
            baseline_run_id=args.baseline_run_id,
            candidate_run_id=args.candidate_run_id,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
