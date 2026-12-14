"""Build deterministic segment-speed plans for real ENC-derived route candidates."""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

from shipnav.speed_planner import SpeedConstraints, optimize_route_speed
from shipnav.speed_planner.speed_optimizer import OBJECTIVE_WEIGHTS


def _parse_list(value: str, *, label: str) -> list[str]:
    items = [item.strip() for item in value.split(",") if item.strip()]
    if not items:
        raise argparse.ArgumentTypeError(f"{label} must contain at least one value")
    return items


def _load_candidates(path: Path) -> dict[int, list[tuple[float, float]]]:
    grouped: dict[int, list[tuple[int, float, float]]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        required = {"candidate_id", "sequence", "east_m", "north_m"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f"{path} must contain columns {sorted(required)}")
        for row in reader:
            candidate_id = int(row["candidate_id"])
            sequence = int(row["sequence"])
            east, north = float(row["east_m"]), float(row["north_m"])
            if not math.isfinite(east) or not math.isfinite(north):
                raise ValueError("route CSV contains non-finite ENU coordinates")
            grouped[candidate_id].append((sequence, east, north))

    candidates: dict[int, list[tuple[float, float]]] = {}
    for candidate_id, entries in sorted(grouped.items()):
        entries.sort(key=lambda item: item[0])
        if [item[0] for item in entries] != list(range(len(entries))):
            raise ValueError(
                f"candidate {candidate_id} has missing or duplicate sequence indices"
            )
        candidates[candidate_id] = [(entry[1], entry[2]) for entry in entries]
    if not candidates:
        raise ValueError(f"no candidates found in {path}")
    return candidates



def _densify_route_with_curvature(
    route: list[tuple[float, float]],
    curvature_profile_per_m: tuple[float, ...] | None,
    *,
    max_segment_length_m: float,
) -> tuple[list[tuple[float, float]], tuple[float, ...] | None]:
    """Subdivide long legs so piecewise-acceleration ETA does not span kilometre legs."""
    maximum = float(max_segment_length_m)
    if not math.isfinite(maximum) or maximum <= 0.0:
        raise ValueError("max_segment_length_m must be finite and positive")
    if curvature_profile_per_m is not None and len(curvature_profile_per_m) != len(route):
        raise ValueError("curvature profile length must match the source route")

    points = [route[0]]
    curvatures = (
        [float(curvature_profile_per_m[0])]
        if curvature_profile_per_m is not None
        else None
    )
    for index, (first, second) in enumerate(zip(route, route[1:])):
        distance = math.hypot(second[0] - first[0], second[1] - first[1])
        subdivisions = max(1, math.ceil(distance / maximum))
        for subdivision in range(1, subdivisions + 1):
            fraction = subdivision / subdivisions
            points.append((
                first[0] + fraction * (second[0] - first[0]),
                first[1] + fraction * (second[1] - first[1]),
            ))
            if curvatures is not None:
                first_curvature = float(curvature_profile_per_m[index])
                second_curvature = float(curvature_profile_per_m[index + 1])
                curvatures.append(
                    first_curvature + fraction * (second_curvature - first_curvature)
                )
    return points, tuple(curvatures) if curvatures is not None else None


def _load_curvature_profiles(path: Path) -> dict[int, tuple[float, ...]]:
    """Load complete per-vertex analytic curvature profiles when the CSV supplies them."""
    profiles: dict[int, tuple[float, ...]] = {}
    grouped: dict[int, list[tuple[int, str]]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if "curvature_inv_m" not in (reader.fieldnames or []):
            return profiles
        for row in reader:
            grouped[int(row["candidate_id"])].append(
                (int(row["sequence"]), str(row.get("curvature_inv_m", "")).strip())
            )

    for candidate_id, entries in grouped.items():
        entries.sort(key=lambda item: item[0])
        if [item[0] for item in entries] != list(range(len(entries))):
            raise ValueError(
                f"candidate {candidate_id} curvature profile has missing or duplicate sequence indices"
            )
        supplied = [value for _sequence, value in entries]
        if not any(supplied):
            continue
        if any(not value for value in supplied):
            raise ValueError(
                f"candidate {candidate_id} has a partial curvature profile; "
                "all route points must provide curvature_inv_m"
            )
        values = tuple(float(value) for value in supplied)
        if not all(math.isfinite(value) for value in values):
            raise ValueError(
                f"candidate {candidate_id} curvature profile contains non-finite values"
            )
        profiles[candidate_id] = values
    return profiles


def _optional_finite_float(row: dict[str, str], key: str) -> float | None:
    value = str(row.get(key, "")).strip()
    if not value:
        return None
    parsed = float(value)
    if not math.isfinite(parsed):
        raise ValueError(f"{key} must be finite when supplied")
    return parsed


def _load_robustness_metrics(path: Path | None) -> dict[int, dict[str, Any]]:
    if path is None:
        return {}
    metrics: dict[int, dict[str, Any]] = {}
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            candidate_id = int(row["candidate_id"])
            if candidate_id in metrics:
                raise ValueError(f"duplicate robustness candidate_id: {candidate_id}")
            pass_rate = float(row["pass_rate"])
            if not math.isfinite(pass_rate) or not 0.0 <= pass_rate <= 1.0:
                raise ValueError("robustness pass_rate must be finite and within [0, 1]")
            scenario_count = int(row["scenario_count"])
            geometry_count = int(row.get("geometry_metrics_scenario_count") or 0)
            if scenario_count < 1:
                raise ValueError("robustness scenario_count must be positive")
            if geometry_count != scenario_count:
                raise ValueError(
                    f"candidate {candidate_id} has geometry metrics for "
                    f"{geometry_count}/{scenario_count} conditions"
                )
            metrics[candidate_id] = {
                "pass_rate": pass_rate,
                "scenario_count": scenario_count,
                "geometry_metrics_scenario_count": geometry_count,
                "minimum_signed_buffer_clearance_m": _optional_finite_float(
                    row, "minimum_signed_buffer_clearance_m"
                ),
                "maximum_outside_excursion_depth_m": _optional_finite_float(
                    row, "maximum_outside_excursion_depth_m"
                ),
                "maximum_unsafe_segment_length_m": _optional_finite_float(
                    row, "maximum_unsafe_segment_length_m"
                ),
                "total_unsafe_segment_length_m_sum": _optional_finite_float(
                    row, "total_unsafe_segment_length_m_sum"
                ),
                "unsafe_segment_count_sum": int(row.get("unsafe_segment_count_sum") or 0),
                "unsafe_duration_s_sum": _optional_finite_float(
                    row, "unsafe_duration_s_sum"
                ),
                "minimum_in_water_clearance_m": _optional_finite_float(
                    row, "minimum_in_water_clearance_m"
                ),
            }
            required_geometry_fields = (
                "minimum_signed_buffer_clearance_m",
                "maximum_outside_excursion_depth_m",
                "maximum_unsafe_segment_length_m",
                "total_unsafe_segment_length_m_sum",
                "unsafe_duration_s_sum",
                "minimum_in_water_clearance_m",
            )
            missing_geometry = [
                field for field in required_geometry_fields if metrics[candidate_id][field] is None
            ]
            if missing_geometry:
                raise ValueError(
                    f"candidate {candidate_id} has blank geometry metrics: {missing_geometry}"
                )
            for field in (
                "maximum_outside_excursion_depth_m",
                "maximum_unsafe_segment_length_m",
                "total_unsafe_segment_length_m_sum",
                "unsafe_duration_s_sum",
            ):
                if float(metrics[candidate_id][field]) < 0:
                    raise ValueError(f"{field} must be non-negative")
    return metrics


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write an empty CSV: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _plot_tradeoff(path: Path, summary_rows: list[dict[str, Any]]) -> None:
    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    markers = {"time": "o", "balanced": "s", "energy": "^"}
    figure, axis = plt.subplots(figsize=(9, 6))
    for objective, marker in markers.items():
        selected = [row for row in summary_rows if row["objective"] == objective]
        if not selected:
            continue
        axis.scatter(
            [row["eta_s"] / 60.0 for row in selected],
            [row["relative_energy_proxy_equivalent_distance_m"] for row in selected],
            marker=marker,
            label=objective,
            alpha=0.8,
        )
        for row in selected:
            axis.annotate(
                str(row["candidate_id"]),
                (row["eta_s"] / 60.0, row["relative_energy_proxy_equivalent_distance_m"]),
                fontsize=7,
                xytext=(3, 3),
                textcoords="offset points",
            )
    axis.set_xlabel("Estimated ETA (min)")
    axis.set_ylabel("Relative energy proxy (equivalent-distance m)")
    axis.set_title("ENC candidate speed-plan time / energy-proxy trade-off")
    axis.grid(True, alpha=0.25)
    axis.legend(title="Objective preference")
    figure.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=170)
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--route-points-csv", type=Path, default=Path("results/enc_route_smoke/route_points.csv"))
    parser.add_argument("--output-dir", type=Path, default=Path("results/speed_planning"))
    parser.add_argument("--objectives", default="time,balanced,energy")
    parser.add_argument("--robustness-candidate-csv", type=Path)
    parser.add_argument("--deadline-s", type=float)
    parser.add_argument("--min-speed-mps", type=float, default=1.0)
    parser.add_argument("--max-speed-mps", type=float, default=5.5)
    parser.add_argument("--start-speed-mps", type=float, default=3.568)
    parser.add_argument("--terminal-speed-mps", type=float, default=0.0)
    parser.add_argument("--max-accel-mps2", type=float, default=0.05)
    parser.add_argument("--max-decel-mps2", type=float, default=0.10)
    parser.add_argument("--max-lateral-accel-mps2", type=float, default=0.25)
    parser.add_argument("--max-yaw-rate-radps", type=float, default=0.05)
    parser.add_argument("--minimum-turn-length-m", type=float, default=25.0)
    parser.add_argument("--max-planning-segment-length-m", type=float, default=70.71067811865476)
    parser.add_argument("--reference-speed-mps", type=float, default=3.568)
    parser.add_argument("--speed-scales", default="1.0,0.9,0.8,0.7")
    args = parser.parse_args()

    numeric = (
        args.min_speed_mps,
        args.max_speed_mps,
        args.start_speed_mps,
        args.terminal_speed_mps,
        args.max_accel_mps2,
        args.max_decel_mps2,
        args.max_lateral_accel_mps2,
        args.max_yaw_rate_radps,
        args.minimum_turn_length_m,
        args.max_planning_segment_length_m,
        args.reference_speed_mps,
    )
    if not all(math.isfinite(value) for value in numeric):
        parser.error("all speed-planning parameters must be finite")
    if args.deadline_s is not None and (
        not math.isfinite(args.deadline_s) or args.deadline_s <= 0
    ):
        parser.error("deadline-s must be finite and positive")
    try:
        objectives = _parse_list(args.objectives, label="--objectives")
        scales = [float(value) for value in _parse_list(args.speed_scales, label="--speed-scales")]
        if any(not math.isfinite(value) for value in scales):
            raise ValueError("speed scales must be finite")
        constraints = SpeedConstraints(
            min_speed_mps=args.min_speed_mps,
            max_speed_mps=args.max_speed_mps,
            start_speed_mps=args.start_speed_mps,
            terminal_speed_mps=args.terminal_speed_mps,
            max_accel_mps2=args.max_accel_mps2,
            max_decel_mps2=args.max_decel_mps2,
            max_lateral_accel_mps2=args.max_lateral_accel_mps2,
            max_yaw_rate_radps=args.max_yaw_rate_radps,
            minimum_turn_length_m=args.minimum_turn_length_m,
        )
        for objective in objectives:
            if objective not in {"time", "balanced", "energy"}:
                raise ValueError(f"unknown objective {objective!r}")
    except (ValueError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))

    route_csv = args.route_points_csv.expanduser().resolve()
    if not route_csv.is_file():
        parser.error(f"route points CSV does not exist: {route_csv}")
    candidates = _load_candidates(route_csv)
    curvature_profiles = _load_curvature_profiles(route_csv)
    if set(curvature_profiles) - set(candidates):
        raise ValueError("curvature profile candidate IDs must be present in route points")
    for candidate_id, route in list(candidates.items()):
        candidates[candidate_id], densified_profile = _densify_route_with_curvature(
            route,
            curvature_profiles.get(candidate_id),
            max_segment_length_m=args.max_planning_segment_length_m,
        )
        if densified_profile is not None:
            curvature_profiles[candidate_id] = densified_profile
    robustness_metrics = _load_robustness_metrics(
        args.robustness_candidate_csv.expanduser().resolve()
        if args.robustness_candidate_csv
        else None
    )
    missing_robustness_ids = set(candidates) - set(robustness_metrics)
    extra_robustness_ids = set(robustness_metrics) - set(candidates)
    if robustness_metrics and (missing_robustness_ids or extra_robustness_ids):
        raise ValueError(
            "robustness candidate IDs must match ENC routes; "
            f"missing={sorted(missing_robustness_ids)}, extra={sorted(extra_robustness_ids)}"
        )

    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    summary_rows: list[dict[str, Any]] = []
    profile_rows: list[dict[str, Any]] = []
    rejected_rows: list[dict[str, Any]] = []

    for candidate_id, route in candidates.items():
        for objective in objectives:
            result = optimize_route_speed(
                route,
                objective=objective,
                constraints=constraints,
                speed_scales=scales,
                reference_speed_mps=args.reference_speed_mps,
                curvature_profile_per_m=curvature_profiles.get(candidate_id),
            )
            selected = result.selected
            deadline_margin = (
                args.deadline_s - selected.eta_s
                if args.deadline_s is not None
                else None
            )
            summary_rows.append(
                {
                    "candidate_id": candidate_id,
                    "objective": objective,
                    "objective_time_weight": OBJECTIVE_WEIGHTS[objective][0],
                    "objective_energy_weight": OBJECTIVE_WEIGHTS[objective][1],
                    "selected_speed_scale": selected.speed_scale,
                    "segment_count": len(result.segments),
                    "route_length_m": sum(segment.length_m for segment in result.segments),
                    "curvature_source": (
                        "analytic_route_points_csv"
                        if candidate_id in curvature_profiles
                        else "discrete_course_change_proxy"
                    ),
                    "max_curvature_proxy_per_m": max(
                        (segment.curvature_proxy_per_m for segment in result.segments),
                        default=0.0,
                    ),
                    "eta_s": selected.eta_s,
                    "deadline_s": args.deadline_s,
                    "deadline_margin_s": deadline_margin,
                    "relative_energy_proxy_equivalent_distance_m": selected.relative_energy_proxy_m,
                    "normalized_objective": selected.normalized_objective,
                    "min_node_speed_mps": min(selected.node_speed_profile.node_speeds_mps),
                    "max_node_speed_mps": max(selected.node_speed_profile.node_speeds_mps),
                    "max_lateral_accel_proxy_mps2": selected.node_speed_profile.max_lateral_accel_proxy_mps2,
                    "max_yaw_rate_proxy_radps": selected.node_speed_profile.max_yaw_rate_proxy_radps,
                    "feasible_speed_scales": ";".join(
                        f"{candidate.speed_scale:g}" for candidate in result.feasible_candidates
                    ),
                    "rejected_speed_scales": ";".join(
                        f"{value:g}" for value in result.rejected_speed_scales
                    ),
                    "robustness_pass_rate": (
                        robustness_metrics[candidate_id]["pass_rate"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "robustness_scenario_count": (
                        robustness_metrics[candidate_id]["scenario_count"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "geometry_metrics_scenario_count": (
                        robustness_metrics[candidate_id]["geometry_metrics_scenario_count"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "minimum_signed_buffer_clearance_m": (
                        robustness_metrics[candidate_id]["minimum_signed_buffer_clearance_m"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "maximum_outside_excursion_depth_m": (
                        robustness_metrics[candidate_id]["maximum_outside_excursion_depth_m"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "maximum_unsafe_segment_length_m": (
                        robustness_metrics[candidate_id]["maximum_unsafe_segment_length_m"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "total_unsafe_segment_length_m_sum": (
                        robustness_metrics[candidate_id]["total_unsafe_segment_length_m_sum"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "unsafe_segment_count_sum": (
                        robustness_metrics[candidate_id]["unsafe_segment_count_sum"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "unsafe_duration_s_sum": (
                        robustness_metrics[candidate_id]["unsafe_duration_s_sum"]
                        if candidate_id in robustness_metrics else None
                    ),
                    "minimum_in_water_clearance_m": (
                        robustness_metrics[candidate_id]["minimum_in_water_clearance_m"]
                        if candidate_id in robustness_metrics else None
                    ),
                }
            )
            for index, segment in enumerate(result.segments):
                start_speed = selected.node_speed_profile.node_speeds_mps[index]
                end_speed = selected.node_speed_profile.node_speeds_mps[index + 1]
                profile_rows.append(
                    {
                        "candidate_id": candidate_id,
                        "objective": objective,
                        "segment_index": index,
                        "start_east_m": segment.start_east_m,
                        "start_north_m": segment.start_north_m,
                        "end_east_m": segment.end_east_m,
                        "end_north_m": segment.end_north_m,
                        "length_m": segment.length_m,
                        "course_rad": segment.course_rad,
                        "curvature_proxy_per_m": segment.curvature_proxy_per_m,
                        "turn_angle_start_rad": segment.turn_angle_start_rad,
                        "turn_angle_end_rad": segment.turn_angle_end_rad,
                        "entry_speed_mps": start_speed,
                        "exit_speed_mps": end_speed,
                        "reference_speed_mps": selected.segment_reference_speeds_mps[index],
                        "segment_eta_s": selected.segment_eta_s[index],
                        "relative_energy_proxy_equivalent_distance_m": (
                            segment.length_m
                            * (0.5 * (start_speed**2 + end_speed**2))
                            / args.reference_speed_mps**2
                        ),
                    }
                )
            for rejected_scale in result.rejected_speed_scales:
                rejected_rows.append(
                    {
                        "candidate_id": candidate_id,
                        "objective": objective,
                        "rejected_speed_scale": rejected_scale,
                        "reason": "kinematic_or_turn_constraint_infeasible",
                    }
                )
            print(
                f"candidate={candidate_id} objective={objective} "
                f"eta_s={selected.eta_s:.1f} "
                f"energy_proxy_m={selected.relative_energy_proxy_m:.1f} "
                f"speed_scale={selected.speed_scale:.2f}"
            )

    _write_csv(output_dir / "speed_plan_summary.csv", summary_rows)
    _write_csv(output_dir / "speed_profile_segments.csv", profile_rows)
    if rejected_rows:
        _write_csv(output_dir / "rejected_speed_scales.csv", rejected_rows)
    _plot_tradeoff(output_dir / "speed_plan_tradeoff.png", summary_rows)

    metadata = {
        "status": "completed",
        "route_source": str(route_csv),
        "candidate_count": len(candidates),
        "max_planning_segment_length_m": args.max_planning_segment_length_m,
        "curvature_profile_source_by_candidate": {
            str(candidate_id): (
                "analytic_route_points_csv"
                if candidate_id in curvature_profiles
                else "discrete_course_change_proxy"
            )
            for candidate_id in sorted(candidates)
        },
        "objective_preferences": objectives,
        "objective_weights": {
            name: {
                "time": OBJECTIVE_WEIGHTS[name][0],
                "relative_energy_proxy": OBJECTIVE_WEIGHTS[name][1],
            }
            for name in objectives
        },
        "speed_scales_tested": scales,
        "constraints": {
            "min_speed_mps": constraints.min_speed_mps,
            "max_speed_mps": constraints.max_speed_mps,
            "start_speed_mps": constraints.start_speed_mps,
            "terminal_speed_mps": constraints.terminal_speed_mps,
            "max_accel_mps2": constraints.max_accel_mps2,
            "max_decel_mps2": constraints.max_decel_mps2,
            "max_lateral_accel_mps2": constraints.max_lateral_accel_mps2,
            "max_yaw_rate_radps": constraints.max_yaw_rate_radps,
            "minimum_turn_length_m": constraints.minimum_turn_length_m,
        },
        "deadline_s": args.deadline_s,
        "reference_speed_mps_for_energy_proxy": args.reference_speed_mps,
        "robustness_input_csv": (
            str(args.robustness_candidate_csv.expanduser().resolve())
            if args.robustness_candidate_csv
            else None
        ),
        "robustness_input_scenario_count": (
            next(iter(robustness_metrics.values()))["scenario_count"]
            if robustness_metrics else None
        ),
        "robustness_geometry_metrics": (
            "signed safe-water clearance and excursion metrics from the supplied complete OFAT summary"
            if robustness_metrics else None
        ),
        "scope_notes": [
            "This is a deterministic speed-scale grid-search baseline, not a continuous optimizer.",
            "A complete analytic curvature_inv_m profile in the route-point CSV is used directly; routes without that field use the discrete waypoint course-change proxy.",
            "Lateral-acceleration and yaw-rate limits are explicit planning assumptions, not calibrated target-vessel limits.",
            f"Routes are subdivided so no planning segment exceeds {args.max_planning_segment_length_m:g} m before piecewise-constant-acceleration ETA estimation.",
            "ETA assumes piecewise constant acceleration between the densified waypoint speeds; additional within-segment speed changes are not represented.",
            "The relative energy proxy is proportional to integral(v^2 ds) under a constant resistance/efficiency coefficient; it is not kWh, shaft energy or fuel consumption.",
            "Robustness pass rate is reported as a separate diagnostic; it is not folded into a weighted scalar objective.",
            "KVLCC2_L64 and the current static ENC are benchmark fixtures, not the thesis target vessel or a navigation product.",
        ],
    }
    (output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "status": "completed",
                "candidate_count": len(candidates),
                "plan_count": len(summary_rows),
                "objectives": objectives,
                "output_dir": str(output_dir),
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
