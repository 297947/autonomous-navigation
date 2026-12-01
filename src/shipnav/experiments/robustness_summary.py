"""Combine deterministic MMG route-robustness campaign summaries."""

from __future__ import annotations

import csv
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

            combined_rows.append(
                {
                    "campaign_id": campaign_id,
                    "scenario_key": scenario_key,
                    "scenario_id": scenario_id,
                    "scenario_type": str(row.get("scenario_type", "")),
                    "candidate_id": candidate_id,
                    "feasible": _parse_bool(row.get("feasible", ""), field="feasible"),
                    "failure_reason": str(row.get("failure_reason", "")),
                    "speed_mps": _finite_float(row, "speed_mps"),
                    "initial_heading_offset_deg": _finite_float(
                        row, "initial_heading_offset_deg"
                    ),
                    "heading_kp": _finite_float(row, "heading_kp"),
                    "yaw_rate_kd": _finite_float(row, "yaw_rate_kd"),
                    "simulation_time_s": _finite_float(row, "simulation_time_s"),
                    "max_cross_track_m": _finite_float(row, "max_cross_track_m"),
                    "unsafe_segment_length_m": _finite_float(
                        row, "unsafe_segment_length_m"
                    ),
                    "min_buffer_margin_m": _finite_float(row, "min_buffer_margin_m"),
                }
            )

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
        summaries.append(
            {
                "candidate_id": candidate_id,
                "scenario_count": len(selected),
                "feasible_count": feasible_count,
                "pass_rate": feasible_count / len(selected),
                "robust_across_all_scenarios": feasible_count == len(selected),
                "failure_scenarios_json": __import__("json").dumps(
                    failed_conditions, ensure_ascii=False
                ),
                "max_cross_track_m": max(
                    float(row["max_cross_track_m"]) for row in selected
                ),
                "max_unsafe_segment_length_m": max(
                    float(row["unsafe_segment_length_m"]) for row in selected
                ),
                "minimum_buffer_margin_m": min(
                    float(row["min_buffer_margin_m"]) for row in selected
                ),
            }
        )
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
        summaries.append(
            {
                "scenario_key": scenario_key,
                "campaign_id": selected[0]["campaign_id"],
                "scenario_id": selected[0]["scenario_id"],
                "scenario_type": selected[0]["scenario_type"],
                "candidate_count": len(selected),
                "feasible_count": feasible_count,
                "pass_rate": feasible_count / len(selected),
                "failure_reasons_json": __import__("json").dumps(
                    dict(sorted(failures.items())), ensure_ascii=False
                ),
                "max_cross_track_m": max(
                    float(row["max_cross_track_m"]) for row in selected
                ),
                "max_unsafe_segment_length_m": max(
                    float(row["unsafe_segment_length_m"]) for row in selected
                ),
            }
        )
    return summaries
