"""Run paired deep-water and shallow-water conditional MMG sensitivity scenarios.

The Millward correction changes only the frictional-resistance term. The
single-screw/single-rudder architecture and all deep-water hydrodynamic
coefficients remain conditional priors; this is not shallow-water validation.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from statistics import median
from typing import Any

# Make the repository's scripts namespace importable when this file is run directly.
REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
if str(REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(REPOSITORY_ROOT))

from scripts.run_target_conditional_mmg_sensitivity import (  # noqa: E402
    DEFAULT_DATASET,
    DEFAULT_DESIGN_BASIS,
    run_sensitivity,
)
from shipnav.ship_model.mmg_shallow_water import VALIDATED_H_OVER_T_RANGE  # noqa: E402

DEFAULT_H_OVER_T_VALUES = (19.3, 4.0, 3.0, 2.0, 1.5, 1.2)


def _distribution(values: list[float]) -> dict[str, float] | None:
    finite = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not finite:
        return None
    return {
        "count": len(finite),
        "minimum": finite[0],
        "median": float(median(finite)),
        "maximum": finite[-1],
    }


def _paired_sample_identity(report: dict[str, Any]) -> tuple[tuple[int, str], ...]:
    records = report.get("scenario_records")
    if not isinstance(records, list):
        raise ValueError("scenario_records must be a list")
    identity = []
    seen_sample_ids = set()
    for record in records:
        metadata = record.get("metadata", {})
        sample_id = (
            metadata.get("sample_id")
            if record.get("status") == "completed"
            else record.get("sample_id")
        )
        case_id = (
            metadata.get("source_case_id")
            if record.get("status") == "completed"
            else record.get("source_case_id")
        )
        if not isinstance(sample_id, int) or not isinstance(case_id, str):
            raise ValueError("scenario is missing paired sample identity")
        if sample_id in seen_sample_ids:
            raise ValueError(f"duplicate sample_id in scenario records: {sample_id}")
        seen_sample_ids.add(sample_id)
        identity.append((sample_id, case_id))
    if len(identity) != int(report.get("sample_count_requested", -1)):
        raise ValueError("scenario records do not cover every requested prior draw")
    return tuple(sorted(identity))


def _manoeuvre_completion_summary(report: dict[str, Any]) -> dict[str, Any]:
    manoeuvres = (
        "turning_35_starboard",
        "turning_35_port",
        "zigzag_10_10_starboard_first",
        "zigzag_20_20_starboard_first",
    )
    records = report.get("scenario_records", [])
    summary = {}
    for manoeuvre in manoeuvres:
        completed = sum(
            1
            for record in records
            if record.get("status") == "completed"
            and record.get(manoeuvre, {}).get("status") == "completed"
        )
        summary[manoeuvre] = {
            "completed": completed,
            "requested": int(report.get("sample_count_requested", len(records))),
            "completion_rate": (
                completed / int(report.get("sample_count_requested", len(records)))
                if int(report.get("sample_count_requested", len(records))) > 0
                else 0.0
            ),
        }
    return summary


def _hardware_operating_summary(report: dict[str, Any]) -> dict[str, Any]:
    shaft_rates = []
    shaft_powers = []
    operating_speeds = []
    for record in report.get("scenario_records", []):
        if record.get("status") != "completed":
            continue
        propeller = record.get("metadata", {}).get("propeller", {})
        if propeller.get("operating_speed_mps") is not None:
            operating_speeds.append(float(propeller["operating_speed_mps"]))
        if propeller.get("nominal_shaft_rate_rpm") is not None:
            shaft_rates.append(float(propeller["nominal_shaft_rate_rpm"]))
        if propeller.get("nominal_shaft_power_w") is not None:
            shaft_powers.append(float(propeller["nominal_shaft_power_w"]))
    return {
        "operating_speed_mps": _distribution(operating_speeds),
        "nominal_shaft_rate_rpm": _distribution(shaft_rates),
        "nominal_shaft_power_w": _distribution(shaft_powers),
    }


def compare_deep_and_shallow_reports(
    deep_report: dict[str, Any],
    shallow_reports: list[dict[str, Any]],
) -> dict[str, Any]:
    """Compare same-seed prior draws across depth ratios."""
    for report in [deep_report, *shallow_reports]:
        if report.get("status") != (
            "conditional_single_screw_single_rudder_sensitivity_not_target_validation"
        ):
            raise ValueError("all inputs must be conditional MMG sensitivity reports")
        if report.get("architecture") != deep_report.get("architecture"):
            raise ValueError("architecture differs between paired reports")
        if report.get("random_seed") != deep_report.get("random_seed"):
            raise ValueError("random seed differs between paired reports")
        if report.get("sample_count_requested") != deep_report.get(
            "sample_count_requested"
        ):
            raise ValueError("requested sample count differs between paired reports")
        if report.get("water_domain") != deep_report.get("water_domain"):
            raise ValueError("water domain differs between paired reports")
        if report.get("hull_model_form") != deep_report.get("hull_model_form"):
            raise ValueError("hull model form differs between paired reports")
        if report.get("operating_mode") != deep_report.get("operating_mode"):
            raise ValueError("operating mode differs between paired reports")

    baseline_identity = _paired_sample_identity(deep_report)
    comparisons = []
    for report in shallow_reports:
        identity = _paired_sample_identity(report)
        if identity != baseline_identity:
            raise ValueError("deep/shallow reports do not contain identical paired prior draws")
        condition = report.get("shallow_water_condition", {})
        if not condition.get("enabled"):
            raise ValueError("shallow report does not enable the Millward resistance correction")
        h_over_t = float(condition["h_over_t"])
        depth_m = float(condition["water_depth_m"])

        metric_comparisons = {}
        for manoeuvre, deep_metrics in deep_report.get(
            "manoeuvring_summaries", {}
        ).items():
            shallow_metrics = report.get("manoeuvring_summaries", {}).get(
                manoeuvre, {}
            )
            metric_comparisons[manoeuvre] = {}
            for metric in set(deep_metrics) & set(shallow_metrics):
                deep_median = deep_metrics[metric].get("median")
                shallow_median = shallow_metrics[metric].get("median")
                delta = (
                    float(shallow_median) - float(deep_median)
                    if deep_median is not None and shallow_median is not None
                    else None
                )
                relative = (
                    100.0 * delta / float(deep_median)
                    if delta is not None and abs(float(deep_median)) > 1.0e-12
                    else None
                )
                metric_comparisons[manoeuvre][metric] = {
                    "deep_water_median": deep_median,
                    "shallow_water_median": shallow_median,
                    "absolute_change": delta,
                    "relative_change_percent": relative,
                }

        deep_hardware = _hardware_operating_summary(deep_report)
        shallow_hardware = _hardware_operating_summary(report)
        deep_completed = {
            (record["metadata"]["sample_id"], record["metadata"]["source_case_id"])
            for record in deep_report.get("scenario_records", [])
            if record.get("status") == "completed"
        }
        shallow_completed = {
            (record["metadata"]["sample_id"], record["metadata"]["source_case_id"])
            for record in report.get("scenario_records", [])
            if record.get("status") == "completed"
        }
        completed_pair_count = len(deep_completed & shallow_completed)
        comparisons.append(
            {
                "h_over_t": h_over_t,
                "water_depth_m": depth_m,
                "paired_prior_draw_count": len(identity),
                "paired_completed_sample_count": completed_pair_count,
                "sample_identity_match": True,
                "millward_Dk": condition.get("millward_Dk"),
                "operating_point_policy": condition.get("operating_point_policy"),
                "hardware_operating_point": {
                    "deep_water": deep_hardware,
                    "shallow_water": shallow_hardware,
                },
                "manoeuvre_completion": {
                    "deep_water": _manoeuvre_completion_summary(deep_report),
                    "shallow_water": _manoeuvre_completion_summary(report),
                },
                "manoeuvring_metric_comparisons": metric_comparisons,
                "interpretation": (
                    "Paired conditional sensitivity. In constant_speed mode the "
                    "shaft rate is re-solved to maintain 4.5 m/s; in fixed_deep_water_rpm "
                    "mode the deep-water shaft rate is held and the equilibrium speed "
                    "is re-solved at each depth ratio."
                ),
            }
        )

    return {
        "schema_version": 1,
        "status": "paired_shallow_water_resistance_coupled_mmg_sensitivity_not_validation",
        "target_geometry": deep_report.get("target_geometry"),
        "water_domain": deep_report.get("water_domain"),
        "architecture": deep_report.get("architecture"),
        "operating_mode": deep_report.get("operating_mode"),
        "hull_model_form": deep_report.get("hull_model_form"),
        "sample_count_requested": deep_report.get("sample_count_requested"),
        "paired_sample_identity": [
            {"sample_id": sample_id, "source_case_id": case_id}
            for sample_id, case_id in baseline_identity
        ],
        "random_seed": deep_report.get("random_seed"),
        "nominal_speed_mps": deep_report.get("nominal_speed_mps"),
        "deep_water_baseline": {
            "manoeuvring_summaries": deep_report.get("manoeuvring_summaries"),
            "hardware_operating_point": _hardware_operating_summary(deep_report),
            "manoeuvre_completion": _manoeuvre_completion_summary(deep_report),
        },
        "shallow_water_scenarios": comparisons,
        "method": {
            "resistance_correction": "Millward_1989_Dk=0.644*(H/T)^(-1.72)",
            "published_H_over_T_range": list(VALIDATED_H_OVER_T_RANGE),
            "scope": (
                "additional viscous-resistance term only; deep-water hull derivatives, "
                "added masses, wake, thrust deduction and rudder interactions unchanged"
            ),
            "speed_control": (
                "re-solve propeller operating point to maintain nominal speed; "
                "no engine/gearbox power limit is applied"
            ),
        },
        "limitations": [
            (
                "The source shallow-water validation is based on a TPTR pusher-barge, "
                "not this target cargo design."
            ),
            (
                "No shallow-water changes to sway/yaw derivatives or added masses "
                "are included."
            ),
            (
                "Squat, trim, under-keel-clearance feedback and bank interaction "
                "are not modelled."
            ),
            (
                "Current, wind, waves and manoeuvring near channel boundaries "
                "are not modelled."
            ),
            (
                "The target propulsion architecture and propeller/rudder particulars "
                "remain unconfirmed."
            ),
            (
                "This is a paired engineering sensitivity study, not target-vessel "
                "physical validation."
            ),
        ],
        "target_vessel_parameter_file_updated": False,
        "target_vessel_physical_validation_claimed": False,
    }


def run_sweep(
    design_basis: Path,
    dataset: Path,
    sample_count: int,
    seed: int,
    dt_s: float,
    duration_s: float,
    h_over_t_values: tuple[float, ...],
    water_domain: str,
    y_beta_source: str,
    operating_mode: str = "constant_speed",
) -> dict[str, Any]:
    lower, upper = VALIDATED_H_OVER_T_RANGE
    if not h_over_t_values:
        raise ValueError("at least one H/T value is required")
    if len(set(h_over_t_values)) != len(h_over_t_values):
        raise ValueError("H/T values must be unique")
    for ratio in h_over_t_values:
        if not lower <= ratio <= upper:
            raise ValueError(
                f"H/T ratio {ratio} is outside the published range [{lower}, {upper}]"
            )

    deep = run_sensitivity(
        design_basis,
        dataset,
        sample_count,
        seed,
        dt_s,
        duration_s,
        y_beta_source=y_beta_source,
        water_domain=water_domain,
        h_over_t=None,
        operating_mode=operating_mode,
    )
    shallow = [
        run_sensitivity(
            design_basis,
            dataset,
            sample_count,
            seed,
            dt_s,
            duration_s,
            y_beta_source=y_beta_source,
            water_domain=water_domain,
            h_over_t=ratio,
            operating_mode=operating_mode,
        )
        for ratio in h_over_t_values
    ]
    report = compare_deep_and_shallow_reports(deep, shallow)
    report["run_settings"] = {
        "design_basis": str(design_basis),
        "dataset": str(dataset),
        "time_step_s": dt_s,
        "duration_s": duration_s,
        "h_over_t_values": list(h_over_t_values),
        "operating_mode": operating_mode,
    }
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-basis", type=Path, default=DEFAULT_DESIGN_BASIS)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--sample-count", type=int, default=12)
    parser.add_argument("--seed", type=int, default=20261210)
    parser.add_argument("--dt-s", type=float, default=0.05)
    parser.add_argument("--duration-s", type=float, default=120.0)
    parser.add_argument(
        "--h-over-t",
        type=float,
        nargs="+",
        default=list(DEFAULT_H_OVER_T_VALUES),
    )
    parser.add_argument(
        "--operating-mode",
        choices=("constant_speed", "fixed_deep_water_rpm"),
        default="constant_speed",
    )
    parser.add_argument(
        "--water-domain",
        choices=("seawater", "freshwater"),
        default="freshwater",
    )
    parser.add_argument(
        "--y-beta-source",
        choices=("knn_s1_s20", "yoshimura_2025_formula"),
        default="knn_s1_s20",
    )
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    if args.sample_count < 1 or args.dt_s <= 0.0 or args.duration_s <= 0.0:
        parser.error("sample count, timestep and duration must be positive")

    try:
        report = run_sweep(
            args.design_basis,
            args.dataset,
            args.sample_count,
            args.seed,
            args.dt_s,
            args.duration_s,
            tuple(args.h_over_t),
            args.water_domain,
            args.y_beta_source,
            operating_mode=args.operating_mode,
        )
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.error(str(exc))

    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
