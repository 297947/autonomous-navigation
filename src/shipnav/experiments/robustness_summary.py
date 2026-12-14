"""Combine deterministic MMG route-robustness campaign summaries."""

from __future__ import annotations

import csv
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any, Iterable


def _parse_bool(value: str, *, field: str) -> bool:
    normalized = str(value).strip().lower()
    if normalized == "true":
        return True
    if normalized == "false":
        return False
    raise ValueError(f"invalid boolean value for {field}: {value!r}")


def _finite_float(row: dict[str, str], field: str) -> float:
    try:
        value = float(row[field])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"missing or invalid numeric field {field!r}") from exc
    if not math.isfinite(value):
        raise ValueError(f"non-finite numeric field {field!r}")
    return value


def _optional_float(row: dict[str, str], field: str) -> float | None:
    value = str(row.get(field, "")).strip()
    if not value:
        return None
    try:
        parsed = float(value)
    except ValueError as exc:
        raise ValueError(f"invalid optional numeric field {field!r}: {value!r}") from exc
    if not math.isfinite(parsed):
        raise ValueError(f"non-finite optional numeric field {field!r}")
    return parsed


def _optional_int(row: dict[str, str], field: str) -> int | None:
    value = str(row.get(field, "")).strip()
    if not value:
        return None
    try:
        return int(value)
    except ValueError as exc:
        raise ValueError(f"invalid optional integer field {field!r}: {value!r}") from exc


def _first_optional_float(row: dict[str, str], fields: tuple[str, ...]) -> float | None:
    for field in fields:
        if str(row.get(field, "")).strip():
            return _optional_float(row, field)
    return None


_GEOMETRY_FLOAT_FIELDS = (
    "min_signed_buffer_clearance_m",
    "max_outside_excursion_depth_m",
    "total_unsafe_segment_length_m",
    "unsafe_duration_s",
    "first_violation_time_s",
    "min_in_water_clearance_m",
    "geometry_sample_spacing_m",
)
_GEOMETRY_INT_FIELDS = ("unsafe_segment_count", "trajectory_interval_count")


def load_robustness_campaigns(
    campaign_dirs: Iterable[Path],
) -> tuple[list[dict[str, Any]], list[str], list[int]]:
    """Load campaign CSVs, namespace scenario IDs, and validate candidate coverage."""
    directories = [Path(path).expanduser().resolve() for path in campaign_dirs]
    if not directories:
        raise ValueError("at least one campaign directory is required")

    campaign_ids = [directory.name for directory in directories]
    if len(campaign_ids) != len(set(campaign_ids)):
        raise ValueError("campaign directory names must be unique")

    combined_rows: list[dict[str, Any]] = []
    scenario_keys: list[str] = []
    expected_candidate_ids: set[int] | None = None

    for directory, campaign_id in zip(directories, campaign_ids, strict=True):
        if not directory.is_dir():
            raise FileNotFoundError(f"campaign directory does not exist: {directory}")
        summary_path = directory / "robustness_summary.csv"
        if not summary_path.is_file():
            raise FileNotFoundError(f"campaign summary is missing: {summary_path}")

        with summary_path.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            raise ValueError(f"campaign summary is empty: {summary_path}")

        campaign_candidates: set[int] = set()
        scenario_candidates: dict[str, set[int]] = {}
        seen_rows: set[tuple[str, int]] = set()

        for row in rows:
            scenario_id = str(row.get("scenario_id", "")).strip()
            if not scenario_id:
                raise ValueError(f"blank scenario_id in {summary_path}")
            try:
                candidate_id = int(row["candidate_id"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"invalid candidate_id in {summary_path}") from exc

            scenario_key = f"{campaign_id}/{scenario_id}"
            row_key = (scenario_key, candidate_id)
            if row_key in seen_rows:
                raise ValueError(f"duplicate candidate/scenario row: {row_key}")
            seen_rows.add(row_key)
            campaign_candidates.add(candidate_id)
            scenario_candidates.setdefault(scenario_key, set()).add(candidate_id)

            parsed: dict[str, Any] = {
                "campaign_id": campaign_id,
                "scenario_key": scenario_key,
                "scenario_id": scenario_id,
                "scenario_type": str(row.get("scenario_type", "")),
                "candidate_id": candidate_id,
                "feasible": _parse_bool(row.get("feasible", ""), field="feasible"),
                "failure_reason": str(row.get("failure_reason", "")),
                "speed_mps": _finite_float(row, "speed_mps"),
                "initial_heading_offset_deg": _finite_float(row, "initial_heading_offset_deg"),
                "heading_kp": _finite_float(row, "heading_kp"),
                "yaw_rate_kd": _finite_float(row, "yaw_rate_kd"),
                "simulation_time_s": _finite_float(row, "simulation_time_s"),
                "max_cross_track_m": _finite_float(row, "max_cross_track_m"),
                "unsafe_segment_length_m_legacy": _optional_float(row, "unsafe_segment_length_m"),
                "legacy_min_unsigned_boundary_distance_m": _first_optional_float(
                    row,
                    ("legacy_min_unsigned_boundary_distance_m", "min_legacy_unsigned_boundary_distance_m", "min_buffer_margin_m"),
                ),
                "time_step_s": _optional_float(row, "time_step_s"),
                "max_duration_s": _optional_float(row, "max_duration_s"),
            }
            for field in _GEOMETRY_FLOAT_FIELDS:
                parsed[field] = _optional_float(row, field)
            for field in _GEOMETRY_INT_FIELDS:
                parsed[field] = _optional_int(row, field)
            parsed["geometry_metrics_available"] = parsed["min_signed_buffer_clearance_m"] is not None
            combined_rows.append(parsed)

        if expected_candidate_ids is None:
            expected_candidate_ids = campaign_candidates
        elif campaign_candidates != expected_candidate_ids:
            raise ValueError(
                f"campaign {campaign_id} candidate IDs {sorted(campaign_candidates)} "
                f"do not match expected {sorted(expected_candidate_ids)}"
            )

        for scenario_key, candidate_ids in scenario_candidates.items():
            if candidate_ids != campaign_candidates:
                raise ValueError(
                    f"scenario {scenario_key} has candidate IDs {sorted(candidate_ids)}; "
                    f"expected {sorted(campaign_candidates)}"
                )
            scenario_keys.append(scenario_key)

    if expected_candidate_ids is None or not combined_rows:
        raise ValueError("no robustness simulation rows were loaded")
    return combined_rows, scenario_keys, sorted(expected_candidate_ids)


def _geometry_aggregate(rows: list[dict[str, Any]]) -> dict[str, Any]:
    available = [row for row in rows if row.get("geometry_metrics_available")]
    if not available:
        return {
            "geometry_metrics_scenario_count": 0,
            "minimum_signed_buffer_clearance_m": "",
            "maximum_outside_excursion_depth_m": "",
            "maximum_unsafe_segment_length_m": "",
            "total_unsafe_segment_length_m_sum": "",
            "unsafe_segment_count_sum": "",
            "unsafe_duration_s_sum": "",
            "maximum_unsafe_duration_s": "",
            "earliest_first_violation_time_s": "",
            "minimum_in_water_clearance_m": "",
            "minimum_legacy_unsigned_boundary_distance_m": "",
        }
    first_times = [float(r["first_violation_time_s"]) for r in available if r.get("first_violation_time_s") is not None]
    in_water = [float(r["min_in_water_clearance_m"]) for r in available if r.get("min_in_water_clearance_m") is not None]
    legacy = [float(r["legacy_min_unsigned_boundary_distance_m"]) for r in rows if r.get("legacy_min_unsigned_boundary_distance_m") is not None]
    return {
        "geometry_metrics_scenario_count": len(available),
        "minimum_signed_buffer_clearance_m": min(float(r["min_signed_buffer_clearance_m"]) for r in available),
        "maximum_outside_excursion_depth_m": max(float(r["max_outside_excursion_depth_m"] or 0.0) for r in available),
        "maximum_unsafe_segment_length_m": max(float(r["total_unsafe_segment_length_m"] or 0.0) for r in available),
        "total_unsafe_segment_length_m_sum": sum(float(r["total_unsafe_segment_length_m"] or 0.0) for r in available),
        "unsafe_segment_count_sum": sum(int(r["unsafe_segment_count"] or 0) for r in available),
        "unsafe_duration_s_sum": sum(float(r["unsafe_duration_s"] or 0.0) for r in available),
        "maximum_unsafe_duration_s": max(float(r["unsafe_duration_s"] or 0.0) for r in available),
        "earliest_first_violation_time_s": min(first_times) if first_times else "",
        "minimum_in_water_clearance_m": min(in_water) if in_water else "",
        "minimum_legacy_unsigned_boundary_distance_m": min(legacy) if legacy else "",
    }


def summarize_robustness_candidates(
    rows: list[dict[str, Any]],
    candidate_ids: list[int],
    expected_scenario_count: int,
) -> list[dict[str, Any]]:
    """Summarize route pass rates without inventing a weighted composite score."""
    summaries: list[dict[str, Any]] = []
    for candidate_id in candidate_ids:
        selected = [row for row in rows if int(row["candidate_id"]) == candidate_id]
        if len(selected) != expected_scenario_count:
            raise ValueError(
                f"candidate {candidate_id} has {len(selected)} rows; "
                f"expected {expected_scenario_count}"
            )
        feasible_count = sum(bool(row["feasible"]) for row in selected)
        failed_conditions = sorted(
            str(row["scenario_key"]) for row in selected if not bool(row["feasible"])
        )
        summary = {
            "candidate_id": candidate_id,
            "scenario_count": len(selected),
            "feasible_count": feasible_count,
            "pass_rate": feasible_count / len(selected),
            "robust_across_all_scenarios": feasible_count == len(selected),
            "failure_scenarios_json": json.dumps(failed_conditions, ensure_ascii=False),
            "max_cross_track_m": max(float(row["max_cross_track_m"]) for row in selected),
            "max_unsafe_segment_length_m_legacy": max(
                float(row["unsafe_segment_length_m_legacy"] or 0.0) for row in selected
            ),
        }
        summary.update(_geometry_aggregate(selected))
        summaries.append(summary)
    return summaries


def summarize_robustness_scenarios(
    rows: list[dict[str, Any]],
    scenario_keys: list[str],
    candidate_count: int,
) -> list[dict[str, Any]]:
    """Summarize each campaign/scenario pair and preserve failure categories."""
    summaries: list[dict[str, Any]] = []
    for scenario_key in scenario_keys:
        selected = [row for row in rows if row["scenario_key"] == scenario_key]
        if len(selected) != candidate_count:
            raise ValueError(
                f"scenario {scenario_key} has {len(selected)} routes; "
                f"expected {candidate_count}"
            )
        feasible_count = sum(bool(row["feasible"]) for row in selected)
        failures = Counter(
            str(row["failure_reason"])
            for row in selected
            if not bool(row["feasible"])
        )
        summary = {
            "scenario_key": scenario_key,
            "campaign_id": selected[0]["campaign_id"],
            "scenario_id": selected[0]["scenario_id"],
            "scenario_type": selected[0]["scenario_type"],
            "candidate_count": len(selected),
            "feasible_count": feasible_count,
            "pass_rate": feasible_count / len(selected),
            "failure_reasons_json": json.dumps(dict(sorted(failures.items())), ensure_ascii=False),
            "max_cross_track_m": max(float(row["max_cross_track_m"]) for row in selected),
            "speed_mps": selected[0]["speed_mps"],
            "initial_heading_offset_deg": selected[0]["initial_heading_offset_deg"],
            "heading_kp": selected[0]["heading_kp"],
            "yaw_rate_kd": selected[0]["yaw_rate_kd"],
            "time_step_s": selected[0]["time_step_s"],
            "max_duration_s": selected[0]["max_duration_s"],
        }
        summary.update(_geometry_aggregate(selected))
        summaries.append(summary)
    return summaries
