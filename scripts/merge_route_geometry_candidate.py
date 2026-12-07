"""Merge a new route's MMG robustness evidence with archived routes on common run configurations.

This is offline CSV/metadata processing only. It never invokes the MMG integrator.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    fields: list[str] = []
    for row in rows:
        for key in row:
            if key not in fields:
                fields.append(key)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def merge_campaign_pair(
    base_campaign_dir: Path,
    candidate_campaign_dir: Path,
    output_campaign_dir: Path,
    *,
    candidate_id: int,
    exclude_scenario_id: str | None = None,
) -> dict[str, Any]:
    """Merge one new route into an archived campaign after exact duplicate removal."""
    base_path = base_campaign_dir / "robustness_summary.csv"
    candidate_path = candidate_campaign_dir / "robustness_summary.csv"
    if not base_path.is_file() or not candidate_path.is_file():
        raise FileNotFoundError("base and candidate campaign summaries must both exist")
    base_rows = _read_csv(base_path)
    candidate_rows = _read_csv(candidate_path)
    if not base_rows or not candidate_rows:
        raise ValueError("base and candidate campaign summaries must be non-empty")

    base_ids = {int(row["candidate_id"]) for row in base_rows}
    candidate_ids = {int(row["candidate_id"]) for row in candidate_rows}
    if candidate_id in base_ids:
        raise ValueError(f"candidate {candidate_id} already exists in base campaign")
    if candidate_ids != {candidate_id}:
        raise ValueError(
            f"candidate campaign must contain only {candidate_id}, got {sorted(candidate_ids)}"
        )

    base_scenarios = {str(row["scenario_id"]) for row in base_rows}
    candidate_scenarios = {str(row["scenario_id"]) for row in candidate_rows}
    if exclude_scenario_id is not None:
        if exclude_scenario_id not in base_scenarios:
            raise ValueError(
                f"duplicate scenario {exclude_scenario_id!r} is absent from base campaign"
            )
        base_rows = [
            row for row in base_rows
            if str(row["scenario_id"]) != exclude_scenario_id
        ]
        base_scenarios.remove(exclude_scenario_id)
    if base_scenarios != candidate_scenarios:
        raise ValueError(
            "base and candidate scenario sets differ after duplicate removal: "
            f"base_only={sorted(base_scenarios - candidate_scenarios)}, "
            f"candidate_only={sorted(candidate_scenarios - base_scenarios)}"
        )

    merged_rows = base_rows + candidate_rows
    scenario_to_ids: dict[str, set[int]] = {}
    seen: set[tuple[str, int]] = set()
    for row in merged_rows:
        scenario_id = str(row["scenario_id"])
        route_id = int(row["candidate_id"])
        key = (scenario_id, route_id)
        if key in seen:
            raise ValueError(f"duplicate scenario/candidate row: {key}")
        seen.add(key)
        scenario_to_ids.setdefault(scenario_id, set()).add(route_id)
    expected_ids = base_ids | {candidate_id}
    if any(ids != expected_ids for ids in scenario_to_ids.values()):
        raise ValueError("each merged scenario must contain every route candidate exactly once")

    merged_rows.sort(key=lambda row: (str(row["scenario_id"]), int(row["candidate_id"])))
    output_campaign_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_campaign_dir / "robustness_summary.csv", merged_rows)
    metadata = {
        "status": "completed",
        "operation": "offline_campaign_row_merge",
        "base_campaign": str(base_campaign_dir),
        "candidate_campaign": str(candidate_campaign_dir),
        "candidate_id_added": candidate_id,
        "base_candidate_ids": sorted(base_ids),
        "merged_candidate_ids": sorted(expected_ids),
        "scenario_count": len(base_scenarios),
        "merged_row_count": len(merged_rows),
        "excluded_duplicate_scenario_id": exclude_scenario_id,
        "mmg_simulations_executed": 0,
    }
    (output_campaign_dir / "merge_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return metadata


def merge_route_tables(
    base_route_points: Path,
    candidate_route_points: Path,
    base_route_candidates: Path,
    candidate_route_candidates: Path,
    output_dir: Path,
    *,
    candidate_id: int,
) -> dict[str, Any]:
    """Merge route points and candidate metadata, normalizing graph cost semantics."""
    base_points = _read_csv(base_route_points)
    candidate_points = [
        row for row in _read_csv(candidate_route_points)
        if int(row["candidate_id"]) == candidate_id
    ]
    if not candidate_points:
        raise ValueError(f"candidate route points for {candidate_id} are missing")
    if candidate_id in {int(row["candidate_id"]) for row in base_points}:
        raise ValueError(f"candidate route points already contain ID {candidate_id}")
    merged_points = base_points + candidate_points
    merged_points.sort(key=lambda row: (int(row["candidate_id"]), int(row["sequence"])))

    base_candidates = _read_csv(base_route_candidates)
    candidate_candidates = [
        row for row in _read_csv(candidate_route_candidates)
        if int(row["candidate_id"]) == candidate_id
    ]
    if len(candidate_candidates) != 1:
        raise ValueError(f"expected exactly one route-candidate row for {candidate_id}")
    if candidate_id in {int(row["candidate_id"]) for row in base_candidates}:
        raise ValueError(f"route candidate ID {candidate_id} already exists")

    new_candidate = dict(candidate_candidates[0])
    # Existing route candidates use geometric path length as search_cost.
    # Preserve the weighted generation objective separately rather than mixing
    # unlike cost definitions in the downstream Pareto graph-cost objective.
    new_candidate["generation_objective_cost"] = new_candidate.get("search_cost", "")
    new_candidate["search_cost"] = new_candidate["length_m"]
    merged_candidates = base_candidates + [new_candidate]
    merged_candidates.sort(key=lambda row: int(row["candidate_id"]))

    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "route_points.csv", merged_points)
    _write_csv(output_dir / "route_candidates.csv", merged_candidates)
    manifest = {
        "status": "completed",
        "operation": "offline_route_table_merge",
        "candidate_id_added": candidate_id,
        "candidate_count": len(merged_candidates),
        "route_point_count": len(merged_points),
        "route_candidate_count": len(merged_candidates),
        "candidate_search_cost_normalization": (
            "search_cost is normalized to geometric route length for comparability; "
            "the weighted route-generation objective is retained in generation_objective_cost"
        ),
    }
    (output_dir / "route_merge_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-campaign-dirs", nargs=3, required=True, type=Path)
    parser.add_argument("--candidate-campaign-dirs", nargs=3, required=True, type=Path)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--base-route-points", type=Path, required=True)
    parser.add_argument("--candidate-route-points", type=Path, required=True)
    parser.add_argument("--base-route-candidates", type=Path, required=True)
    parser.add_argument("--candidate-route-candidates", type=Path, required=True)
    parser.add_argument("--candidate-id", type=int, default=13)
    parser.add_argument("--exclude-fine-scenario-id", default="nominal")
    parser.add_argument(
        "--keep-fine-nominal",
        action="store_true",
        help="Keep the fine-campaign nominal row when the base matrix has already deduplicated it",
    )
    args = parser.parse_args()

    if len({path.name for path in args.base_campaign_dirs}) != 3:
        parser.error("base campaign directory names must be unique")
    if len({path.name for path in args.candidate_campaign_dirs}) != 3:
        parser.error("candidate campaign directory names must be unique")

    output_root = args.output_dir.expanduser().resolve()
    merged_campaign_dirs: list[Path] = []
    campaigns = []
    for index, (base_dir, candidate_dir) in enumerate(
        zip(args.base_campaign_dirs, args.candidate_campaign_dirs, strict=True)
    ):
        name = ("main", "refinement", "fine")[index]
        output_campaign = output_root / f"campaign_{name}"
        excluded = (
            args.exclude_fine_scenario_id
            if index == 2 and not args.keep_fine_nominal
            else None
        )
        result = merge_campaign_pair(
            base_dir.expanduser().resolve(),
            candidate_dir.expanduser().resolve(),
            output_campaign,
            candidate_id=args.candidate_id,
            exclude_scenario_id=excluded,
        )
        merged_campaign_dirs.append(output_campaign)
        campaigns.append(result)

    route_tables = merge_route_tables(
        args.base_route_points.expanduser().resolve(),
        args.candidate_route_points.expanduser().resolve(),
        args.base_route_candidates.expanduser().resolve(),
        args.candidate_route_candidates.expanduser().resolve(),
        output_root,
        candidate_id=args.candidate_id,
    )
    manifest = {
        "status": "completed",
        "operation": "offline_merge_of_new_route_into_common_robustness_matrix",
        "candidate_id_added": args.candidate_id,
        "mmg_simulations_executed": 0,
        "exact_duplicate_configuration_removed": {
            "campaign": "fine",
            "scenario_id": args.exclude_fine_scenario_id,
        },
        "merged_campaigns": campaigns,
        "route_tables": route_tables,
        "merged_campaign_dirs": [str(path) for path in merged_campaign_dirs],
        "common_unique_run_configuration_count": sum(
            int(item["scenario_count"]) for item in campaigns
        ),
    }
    (output_root / "route_candidate_merge_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
