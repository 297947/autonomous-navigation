"""Compare conditional MMG sensitivity reports for freshwater and seawater loading.

The two runs are independently geometry-conditioned prior ensembles. Their
summary differences therefore combine hydrostatic density/draft effects and
small changes in empirical-prior neighbour weights caused by the freshwater B/T
feature. They are not a paired experiment isolating water density alone.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from statistics import median
from typing import Any


def _read_report(path: Path, expected_domain: str) -> dict[str, Any]:
    report = json.loads(path.read_text(encoding="utf-8"))
    if report.get("water_domain") != expected_domain:
        raise ValueError(
            f"{path} must contain water_domain={expected_domain!r}"
        )
    if report.get("status") != (
        "conditional_single_screw_single_rudder_sensitivity_not_target_validation"
    ):
        raise ValueError(f"{path} is not a recognized conditional MMG report")
    return report


def _finite_values(values: list[Any]) -> list[float]:
    result = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            continue
        number = float(value)
        if number == number and abs(number) != float("inf"):
            result.append(number)
    return result


def _distribution(values: list[float]) -> dict[str, float] | None:
    if not values:
        return None
    ordered = sorted(values)
    middle = len(ordered) // 2
    if len(ordered) % 2:
        median_value = ordered[middle]
    else:
        median_value = 0.5 * (ordered[middle - 1] + ordered[middle])
    q05_index = max(0, min(len(ordered) - 1, round(0.05 * (len(ordered) - 1))))
    q95_index = max(0, min(len(ordered) - 1, round(0.95 * (len(ordered) - 1))))
    return {
        "count": len(ordered),
        "minimum": ordered[0],
        "q05": ordered[q05_index],
        "median": median_value,
        "q95": ordered[q95_index],
        "maximum": ordered[-1],
    }


def _completed_records(report: dict[str, Any]) -> list[dict[str, Any]]:
    return [
        record
        for record in report.get("scenario_records", [])
        if record.get("status") == "completed"
    ]


def _hardware_summary(records: list[dict[str, Any]]) -> dict[str, Any]:
    propeller_diameters = []
    rudder_areas = []
    source_case_ids = []
    for record in records:
        metadata = record.get("metadata", {})
        propeller = metadata.get("propeller", {})
        rudder = metadata.get("rudder", {})
        if "diameter_m" in propeller:
            propeller_diameters.append(float(propeller["diameter_m"]))
        if "area_m2" in rudder:
            rudder_areas.append(float(rudder["area_m2"]))
        if metadata.get("source_case_id"):
            source_case_ids.append(str(metadata["source_case_id"]))
    return {
        "propeller_diameter_m": _distribution(propeller_diameters),
        "rudder_area_m2": _distribution(rudder_areas),
        "source_case_ids": sorted(set(source_case_ids)),
    }


def compare_reports(
    seawater: dict[str, Any],
    freshwater: dict[str, Any],
) -> dict[str, Any]:
    for key in ("sample_count_requested", "random_seed", "nominal_speed_mps"):
        if seawater.get(key) != freshwater.get(key):
            raise ValueError(f"seawater/freshwater reports differ in {key}")
    if seawater.get("architecture") != freshwater.get("architecture"):
        raise ValueError("seawater/freshwater architecture mismatch")
    if seawater.get("hull_model_form") != freshwater.get("hull_model_form"):
        raise ValueError("seawater/freshwater hull model-form mismatch")

    sea_geometry = seawater["hydrostatic_loading_condition"]
    fresh_geometry = freshwater["hydrostatic_loading_condition"]
    expected_draft_ratio = (
        sea_geometry["water_density_kg_m3"]
        / fresh_geometry["water_density_kg_m3"]
    )
    observed_draft_ratio = (
        fresh_geometry["operating_draft_m"]
        / sea_geometry["operating_draft_m"]
    )
    if abs(observed_draft_ratio - expected_draft_ratio) > 1.0e-8:
        raise ValueError("freshwater draft does not satisfy the fixed-mass density ratio")

    sea_records = _completed_records(seawater)
    fresh_records = _completed_records(freshwater)
    sea_hardware = _hardware_summary(sea_records)
    fresh_hardware = _hardware_summary(fresh_records)

    metric_comparisons = {}
    sea_summaries = seawater.get("manoeuvring_summaries", {})
    fresh_summaries = freshwater.get("manoeuvring_summaries", {})
    if set(sea_summaries) != set(fresh_summaries):
        raise ValueError("seawater/freshwater manoeuvring metric sets differ")
    for manoeuvre in sea_summaries:
        metric_comparisons[manoeuvre] = {}
        sea_metrics = sea_summaries[manoeuvre]
        fresh_metrics = fresh_summaries[manoeuvre]
        if set(sea_metrics) != set(fresh_metrics):
            raise ValueError(f"metric names differ for {manoeuvre}")
        for metric, sea_stats in sea_metrics.items():
            fresh_stats = fresh_metrics[metric]
            sea_median = sea_stats.get("median")
            fresh_median = fresh_stats.get("median")
            delta = (
                float(fresh_median) - float(sea_median)
                if sea_median is not None and fresh_median is not None
                else None
            )
            relative_delta = (
                100.0 * delta / float(sea_median)
                if delta is not None and abs(float(sea_median)) > 1.0e-12
                else None
            )
            metric_comparisons[manoeuvre][metric] = {
                "seawater": sea_stats,
                "freshwater": fresh_stats,
                "freshwater_minus_seawater_median": delta,
                "relative_median_change_percent": relative_delta,
            }

    sea_case_ids = set(sea_hardware["source_case_ids"])
    fresh_case_ids = set(fresh_hardware["source_case_ids"])
    return {
        "schema_version": 1,
        "status": "unpaired_inland_coastal_conditional_mmg_sensitivity_comparison",
        "architecture": seawater["architecture"],
        "hull_model_form": seawater["hull_model_form"],
        "random_seed": seawater["random_seed"],
        "nominal_speed_mps": seawater["nominal_speed_mps"],
        "sample_counts": {
            "seawater_requested": seawater["sample_count_requested"],
            "seawater_completed": len(sea_records),
            "freshwater_requested": freshwater["sample_count_requested"],
            "freshwater_completed": len(fresh_records),
        },
        "hydrostatic_comparison": {
            "seawater": sea_geometry,
            "freshwater": fresh_geometry,
            "observed_freshwater_to_seawater_draft_ratio": observed_draft_ratio,
            "expected_density_ratio": expected_draft_ratio,
        },
        "appendage_hardware_summaries": {
            "seawater": sea_hardware,
            "freshwater": fresh_hardware,
            "interpretation": (
                "Each run scales propeller diameter and rudder area from the "
                "seawater reference draft; different empirical source-case draws "
                "can still produce different hardware-prior distributions."
            ),
        },
        "empirical_prior_case_overlap": {
            "seawater_unique_cases": len(sea_case_ids),
            "freshwater_unique_cases": len(fresh_case_ids),
            "shared_unique_cases": len(sea_case_ids & fresh_case_ids),
            "seawater_only_cases": sorted(sea_case_ids - fresh_case_ids),
            "freshwater_only_cases": sorted(fresh_case_ids - sea_case_ids),
        },
        "manoeuvring_metric_comparisons": metric_comparisons,
        "interpretation": (
            "Differences combine fixed-mass hydrostatic density/draft changes and "
            "geometry-conditioned empirical-prior reweighting through B/T. This is "
            "not a paired density-only causal comparison and is not target-vessel "
            "physical validation."
        ),
        "limitations": [
            "Deep-water resistance is used; the separate Millward resistance-only correction is not coupled into this MMG run.",
            "Squat, trim, bank interaction, current and wind are not modelled.",
            "Propulsion remains a conditional single-fixed-pitch-propeller/single-rudder architecture.",
            "Engine/gearbox dynamics and measured appendage geometry are unavailable.",
        ],
        "target_vessel_parameter_file_updated": False,
        "target_vessel_physical_validation_claimed": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seawater-json", type=Path, required=True)
    parser.add_argument("--freshwater-json", type=Path, required=True)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        seawater = _read_report(args.seawater_json, "seawater")
        freshwater = _read_report(args.freshwater_json, "freshwater")
        report = compare_reports(seawater, freshwater)
    except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
        parser.error(str(exc))

    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
