"""Compare paired conditional MMG ensembles that differ only in Y_beta source."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

MANOEUVRE_METRICS = {
    "turning_35_starboard": (
        "advance_over_Lpp",
        "tactical_diameter_over_Lpp",
        "max_yaw_rate_deg_s",
        "tail_mean_yaw_rate_deg_s",
        "tail_mean_speed_mps",
        "tail_kinematic_diameter_over_Lpp",
    ),
    "turning_35_port": (
        "advance_over_Lpp",
        "tactical_diameter_over_Lpp",
        "max_yaw_rate_deg_s",
        "tail_mean_yaw_rate_deg_s",
        "tail_mean_speed_mps",
        "tail_kinematic_diameter_over_Lpp",
    ),
    "zigzag_10_10_starboard_first": (
        "t_A_prime",
        "first_overshoot_deg",
        "second_overshoot_deg",
    ),
    "zigzag_20_20_starboard_first": (
        "t_A_prime",
        "first_overshoot_deg",
        "second_overshoot_deg",
    ),
}
INVARIANT_METADATA_PATHS = (
    ("propeller", "diameter_m"),
    ("propeller", "wake_fraction"),
    ("propeller", "thrust_deduction_t_P"),
    ("propeller", "nominal_shaft_rate_rps"),
    ("propeller", "nominal_shaft_power_w"),
    ("rudder", "area_m2"),
    ("rudder", "height_m"),
)


def _summary(values: list[float]) -> dict[str, float] | None:
    finite = [float(value) for value in values if math.isfinite(float(value))]
    if not finite:
        return None
    ordered = sorted(finite)
    return {
        "count": len(ordered),
        "minimum": ordered[0],
        "q05": float(_quantile(ordered, 0.05)),
        "median": float(_quantile(ordered, 0.50)),
        "mean": float(sum(ordered) / len(ordered)),
        "q95": float(_quantile(ordered, 0.95)),
        "maximum": ordered[-1],
    }


def _quantile(ordered: list[float], probability: float) -> float:
    if len(ordered) == 1:
        return ordered[0]
    position = (len(ordered) - 1) * probability
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] + fraction * (ordered[upper] - ordered[lower])


def _metadata_value(record: dict[str, Any], path: tuple[str, str]) -> Any:
    return record.get("metadata", {}).get(path[0], {}).get(path[1])


def compare_paired_y_beta_reports(
    knn_report: dict[str, Any],
    formula_report: dict[str, Any],
) -> dict[str, Any]:
    """Compare sample-paired runs and verify that non-Y-beta inputs are unchanged."""
    expected_knn_source = "knn_s1_s20"
    expected_formula_source = "yoshimura_2025_formula"
    if knn_report.get("hull_model_form", {}).get("Y_beta_source") != expected_knn_source:
        raise ValueError("first report must use Y_beta_source=knn_s1_s20")
    if (
        formula_report.get("hull_model_form", {}).get("Y_beta_source")
        != expected_formula_source
    ):
        raise ValueError("second report must use Y_beta_source=yoshimura_2025_formula")

    if knn_report.get("random_seed") != formula_report.get("random_seed"):
        raise ValueError("paired reports must use the same random seed")
    if knn_report.get("sample_count_requested") != formula_report.get(
        "sample_count_requested"
    ):
        raise ValueError("paired reports must request the same sample count")

    def by_sample(report: dict[str, Any]) -> dict[int, dict[str, Any]]:
        records = report.get("scenario_records")
        if not isinstance(records, list):
            raise ValueError("scenario_records must be a list")
        result = {}
        for record in records:
            metadata = record.get("metadata", {})
            sample_id = metadata.get("sample_id")
            if not isinstance(sample_id, int) or sample_id in result:
                raise ValueError("each report must contain unique integer sample ids")
            result[sample_id] = record
        return result

    knn_records = by_sample(knn_report)
    formula_records = by_sample(formula_report)
    common_ids = sorted(set(knn_records) & set(formula_records))
    if not common_ids:
        raise ValueError("the two reports contain no paired sample ids")

    unpaired_knn = sorted(set(knn_records) - set(formula_records))
    unpaired_formula = sorted(set(formula_records) - set(knn_records))
    invariant_checks = []
    invariant_errors = []
    paired_records = []

    for sample_id in common_ids:
        knn = knn_records[sample_id]
        formula = formula_records[sample_id]
        if knn.get("status") != "completed" or formula.get("status") != "completed":
            continue
        if knn["metadata"].get("source_case_id") != formula["metadata"].get(
            "source_case_id"
        ):
            invariant_errors.append(f"sample {sample_id}: source case differs")
            continue

        sample_invariants = {"sample_id": sample_id, "fields": {}}
        for path in INVARIANT_METADATA_PATHS:
            left = _metadata_value(knn, path)
            right = _metadata_value(formula, path)
            equal = (
                isinstance(left, (int, float))
                and isinstance(right, (int, float))
                and math.isclose(float(left), float(right), rel_tol=1.0e-10, abs_tol=1.0e-10)
            )
            sample_invariants["fields"][".".join(path)] = {
                "knn": left,
                "formula": right,
                "unchanged": equal,
            }
            if not equal:
                invariant_errors.append(
                    f"sample {sample_id}: {'/'.join(path)} changed between branches"
                )
        invariant_checks.append(sample_invariants)
        paired_records.append((sample_id, knn, formula))

    if not paired_records:
        raise ValueError("no sample completed both paired model-form runs")

    comparisons = {}
    for manoeuvre, metrics in MANOEUVRE_METRICS.items():
        comparisons[manoeuvre] = {}
        for metric in metrics:
            knn_values = []
            formula_values = []
            deltas = []
            relative_deltas = []
            per_sample = []
            for sample_id, knn, formula in paired_records:
                knn_result = knn.get(manoeuvre, {})
                formula_result = formula.get(manoeuvre, {})
                if (
                    knn_result.get("status") != "completed"
                    or formula_result.get("status") != "completed"
                ):
                    continue
                knn_value = knn_result.get(metric)
                formula_value = formula_result.get(metric)
                if knn_value is None or formula_value is None:
                    continue
                knn_value = float(knn_value)
                formula_value = float(formula_value)
                if not math.isfinite(knn_value) or not math.isfinite(formula_value):
                    continue
                delta = formula_value - knn_value
                relative = (
                    100.0 * delta / abs(knn_value)
                    if abs(knn_value) > 1.0e-12
                    else None
                )
                knn_values.append(knn_value)
                formula_values.append(formula_value)
                deltas.append(delta)
                if relative is not None:
                    relative_deltas.append(relative)
                per_sample.append(
                    {
                        "sample_id": sample_id,
                        "knn": knn_value,
                        "formula": formula_value,
                        "delta_formula_minus_knn": delta,
                        "relative_delta_percent": relative,
                    }
                )
            comparisons[manoeuvre][metric] = {
                "knn_summary": _summary(knn_values),
                "formula_summary": _summary(formula_values),
                "paired_delta_summary": _summary(deltas),
                "paired_relative_delta_percent_summary": _summary(relative_deltas),
                "per_sample": per_sample,
            }

    return {
        "schema_version": 1,
        "status": (
            "paired_y_beta_model_form_sensitivity"
            if not invariant_errors and not unpaired_knn and not unpaired_formula
            else "paired_y_beta_comparison_with_pairing_or_invariance_warnings"
        ),
        "model_forms": {
            "knn": knn_report["hull_model_form"],
            "formula": formula_report["hull_model_form"],
        },
        "random_seed": knn_report["random_seed"],
        "sample_count_requested": knn_report["sample_count_requested"],
        "sample_count_paired_and_completed": len(paired_records),
        "unpaired_knn_sample_ids": unpaired_knn,
        "unpaired_formula_sample_ids": unpaired_formula,
        "non_Y_beta_input_invariance": {
            "all_unchanged": not invariant_errors,
            "checks": invariant_checks,
            "errors": invariant_errors,
        },
        "manoeuvring_metric_comparisons": comparisons,
        "interpretation": (
            "Paired model-form sensitivity only. The formula branch replaces Y_beta "
            "and leaves the remaining sampled coefficients and physical assumptions "
            "unchanged. This does not identify the target vessel or provide external "
            "physical validation."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knn-report", type=Path, required=True)
    parser.add_argument("--formula-report", type=Path, required=True)
    parser.add_argument("--json-out", type=Path)
    parser.add_argument("--require-invariants", action="store_true")
    args = parser.parse_args()

    try:
        knn_report = json.loads(args.knn_report.read_text(encoding="utf-8"))
        formula_report = json.loads(args.formula_report.read_text(encoding="utf-8"))
        report = compare_paired_y_beta_reports(knn_report, formula_report)
    except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
        parser.error(str(exc))

    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")

    if args.require_invariants and not report["non_Y_beta_input_invariance"]["all_unchanged"]:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
