"""Screen ENC-derived candidate routes with continuous pymaneuvering MMG simulation.

This is a deterministic route-following baseline for research simulation. It checks
whether a KVLCC2_L64 benchmark model can track each static-chart candidate while
respecting configured rudder, rudder-rate, speed, yaw-rate and buffered-water limits.
It is not a COLREGs, dynamic collision-avoidance or real-vessel safety certificate.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
from typing import Any

import numpy as np

from shipnav.global_planner.route_tracking import (
    cumulative_route_lengths,
    lookahead_target,
    project_onto_polyline,
    rate_limit,
    wrap_angle_rad,
)
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.frames import (
    enu_body_state_to_ne,
    enu_heading_to_ne,
    enu_position_to_ne,
    enu_rudder_to_ne,
)
from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter
from shipnav.simulation.colav_controller import PymaneuveringColavController


def _package_version(name: str) -> str | None:
    try:
        return version(name)
    except PackageNotFoundError:
        return None


def _load_candidates(points_csv: Path) -> dict[int, list[tuple[float, float]]]:
    grouped: dict[int, list[tuple[int, float, float]]] = defaultdict(list)
    with points_csv.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            candidate_id = int(row["candidate_id"])
            sequence = int(row["sequence"])
            east = float(row["east_m"])
            north = float(row["north_m"])
            if not math.isfinite(east) or not math.isfinite(north):
                raise ValueError("Route CSV contains non-finite ENU coordinates")
            grouped[candidate_id].append((sequence, east, north))

    candidates: dict[int, list[tuple[float, float]]] = {}
    for candidate_id, entries in sorted(grouped.items()):
        entries.sort(key=lambda item: item[0])
        if [item[0] for item in entries] != list(range(len(entries))):
            raise ValueError(f"Candidate {candidate_id} has missing or duplicate sequence indices")
        route = [(item[1], item[2]) for item in entries]
        cumulative_route_lengths(route)
        candidates[candidate_id] = route
    if not candidates:
        raise ValueError(f"No route candidates found in {points_csv}")
    return candidates


def _parse_candidate_ids(value: str) -> list[int]:
    try:
        parsed = [int(item.strip()) for item in value.split(",") if item.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("--candidate-ids must be comma-separated integers") from exc
    if not parsed or any(candidate_id < 1 for candidate_id in parsed):
        raise argparse.ArgumentTypeError("--candidate-ids must contain positive IDs")
    if len(parsed) != len(set(parsed)):
        raise argparse.ArgumentTypeError("--candidate-ids must not contain duplicates")
    return parsed


def _controller_state_ne(state: ShipState) -> np.ndarray:
    north, east = enu_position_to_ne(state.x_m, state.y_m)
    surge, sway_starboard, yaw_clockwise = enu_body_state_to_ne(
        state.surge_mps, state.sway_mps, state.yaw_rate_radps
    )
    return np.asarray(
        [
            north,
            east,
            enu_heading_to_ne(state.heading_rad),
            surge,
            sway_starboard,
            yaw_clockwise,
        ],
        dtype=float,
    )


def _reference_ne(heading_enu_rad: float, speed_mps: float) -> np.ndarray:
    reference = np.zeros(9, dtype=float)
    reference[2] = enu_heading_to_ne(heading_enu_rad)
    reference[3] = speed_mps
    reference[4] = 0.0
    reference[5] = 0.0
    return reference


def _simulate_candidate(
    candidate_id: int,
    route: list[tuple[float, float]],
    *,
    adapter: PymaneuveringAdapter,
    controller: PymaneuveringColavController,
    navigable_geometry: Any,
    initial_heading_enu_rad: float,
    speed_mps: float,
    dt_s: float,
    max_duration_s: float,
    lookahead_m: float,
    goal_radius_m: float,
    max_cross_track_m: float,
    max_rudder_rad: float,
    max_rudder_rate_radps: float,
    max_yaw_rate_radps: float,
    min_speed_mps: float,
    max_speed_mps: float,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    from shapely.geometry import LineString, Point
    from shipnav.experiments.geometry_metrics import measure_trajectory_geometry

    route_line = LineString(route)
    if not navigable_geometry.covers(route_line):
        empty_geometry_metrics, _ = measure_trajectory_geometry([], navigable_geometry)
        return (
            {
                "candidate_id": candidate_id,
                "feasible": False,
                "failure_reason": "route_outside_buffered_safe_water",
                "reached_goal": False,
                "simulation_time_s": 0.0,
                "route_length_m": route_line.length,
                "actual_track_length_m": 0.0,
                "route_progress_m": 0.0,
                "unsafe_segment_length_m": 0.0,
                "route_outside_segment_length_m": float(
                    route_line.difference(navigable_geometry).length
                ),
                **empty_geometry_metrics,
                "max_cross_track_m": 0.0,
                "max_rudder_deg": 0.0,
                "max_rudder_rate_deg_s": 0.0,
                "max_yaw_rate_radps": 0.0,
                "min_speed_mps": speed_mps,
                "max_speed_mps": speed_mps,
                "min_legacy_unsigned_boundary_distance_m": None,
                "trajectory_points": 0,
                "final_east_m": float(route[0][0]),
                "final_north_m": float(route[0][1]),
            },
            [],
        )

    cumulative = cumulative_route_lengths(route)
    total_route_length = cumulative[-1]
    start_x, start_y = route[0]
    if not navigable_geometry.covers(Point(start_x, start_y)):
        raise RuntimeError(f"Candidate {candidate_id} start is outside buffered safe water")

    state = ShipState(
        x_m=start_x,
        y_m=start_y,
        heading_rad=wrap_angle_rad(initial_heading_enu_rad),
        surge_mps=speed_mps,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )
    controller.reset()
    previous_rudder_enu = 0.0
    trajectory: list[dict[str, Any]] = []
    initial_point = Point(state.x_m, state.y_m)
    min_legacy_unsigned_boundary_distance = float(
        navigable_geometry.boundary.distance(initial_point)
    )
    max_cross_track = 0.0
    max_rudder = 0.0
    max_rudder_rate = 0.0
    max_yaw_rate = 0.0
    min_speed = math.inf
    max_speed = 0.0
    progress_m = 0.0
    segment_index = 0
    simulation_time = 0.0
    reached_goal = False
    failure_reason: str | None = None
    trajectory_length = 0.0
    unsafe_segment_length = 0.0
    maximum_steps = int(math.ceil(max_duration_s / dt_s))
    goal = route[-1]

    trajectory.append(
        {
            "candidate_id": candidate_id,
            "sequence": 0,
            "time_s": 0.0,
            "east_m": state.x_m,
            "north_m": state.y_m,
            "heading_enu_rad": state.heading_rad,
            "surge_mps": state.surge_mps,
            "sway_port_mps": state.sway_mps,
            "yaw_rate_ccw_radps": state.yaw_rate_radps,
            "rudder_port_rad": previous_rudder_enu,
            "propeller_rps": float(adapter.backend.nps_from_u(speed_mps)),
            "cross_track_m": 0.0,
            "route_progress_m": 0.0,
            "legacy_unsigned_boundary_distance_m": min_legacy_unsigned_boundary_distance,
            "outside_segment_length_m": 0.0,
        }
    )

    for step_index in range(1, maximum_steps + 1):
        target, segment_index, progress_m, cross_track = lookahead_target(
            route,
            cumulative,
            (state.x_m, state.y_m),
            lookahead_m,
            min_segment_index=segment_index,
        )
        max_cross_track = max(max_cross_track, cross_track)
        desired_heading = math.atan2(target[1] - state.y_m, target[0] - state.x_m)
        if math.hypot(goal[0] - state.x_m, goal[1] - state.y_m) <= goal_radius_m:
            reached_goal = True
            break

        references = _reference_ne(desired_heading, speed_mps)
        controls_ne = controller.compute_inputs(
            references, _controller_state_ne(state), dt_s
        )
        commanded_rudder_enu = enu_rudder_to_ne(float(controls_ne[0]))
        rudder_enu = rate_limit(
            previous_rudder_enu,
            commanded_rudder_enu,
            max_rudder_rate_radps,
            dt_s,
        )
        rudder_enu = float(
            np.clip(rudder_enu, -max_rudder_rad, max_rudder_rad)
        )
        propeller_rps = float(controls_ne[1])
        if not math.isfinite(propeller_rps):
            failure_reason = "non_finite_propeller_command"
            break

        previous_state = state
        state = adapter.step(
            state,
            rudder_enu,
            propeller_rps,
            dt_s,
        )
        simulation_time = step_index * dt_s
        step_distance = math.hypot(
            state.x_m - previous_state.x_m,
            state.y_m - previous_state.y_m,
        )
        trajectory_length += step_distance

        state_values = (
            state.x_m,
            state.y_m,
            state.heading_rad,
            state.surge_mps,
            state.sway_mps,
            state.yaw_rate_radps,
        )
        if not all(math.isfinite(value) for value in state_values):
            failure_reason = failure_reason or "non_finite_ship_state"
            break

        segment = LineString(
            [
                (previous_state.x_m, previous_state.y_m),
                (state.x_m, state.y_m),
            ]
        )
        if navigable_geometry.covers(segment):
            outside_segment_length = 0.0
        else:
            # Compute the expensive overlay only for a segment already known
            # to leave the safe polygon; normal in-water integration stays cheap.
            outside_segment_length = float(
                segment.difference(navigable_geometry).length
            )
            failure_reason = "trajectory_left_buffered_safe_water"
        unsafe_segment_length += outside_segment_length
        point = Point(state.x_m, state.y_m)
        # This is an unsigned point-to-boundary distance. The separate outside
        # segment length records actual sampled trajectory geometry violations.
        buffer_margin = float(navigable_geometry.boundary.distance(point))
        min_legacy_unsigned_boundary_distance = min(
            min_legacy_unsigned_boundary_distance, buffer_margin
        )

        speed = math.hypot(state.surge_mps, state.sway_mps)
        rudder_rate = abs(rudder_enu - previous_rudder_enu) / dt_s
        max_rudder = max(max_rudder, abs(rudder_enu))
        max_rudder_rate = max(max_rudder_rate, rudder_rate)
        max_yaw_rate = max(max_yaw_rate, abs(state.yaw_rate_radps))
        min_speed = min(min_speed, speed)
        max_speed = max(max_speed, speed)

        trajectory.append(
            {
                "candidate_id": candidate_id,
                "sequence": step_index,
                "time_s": simulation_time,
                "east_m": state.x_m,
                "north_m": state.y_m,
                "heading_enu_rad": state.heading_rad,
                "surge_mps": state.surge_mps,
                "sway_port_mps": state.sway_mps,
                "yaw_rate_ccw_radps": state.yaw_rate_radps,
                "rudder_port_rad": rudder_enu,
                "propeller_rps": propeller_rps,
                "cross_track_m": cross_track,
                "route_progress_m": progress_m,
                "legacy_unsigned_boundary_distance_m": buffer_margin,
                "outside_segment_length_m": outside_segment_length,
            }
        )
        previous_rudder_enu = rudder_enu

        if failure_reason is not None:
            break
        if max_yaw_rate > max_yaw_rate_radps + 1e-9:
            failure_reason = "yaw_rate_limit_exceeded"
            break
        if speed < min_speed_mps or speed > max_speed_mps:
            failure_reason = "speed_limit_exceeded"
            break
        if max_rudder > max_rudder_rad + 1e-9:
            failure_reason = "rudder_angle_limit_exceeded"
            break
        if max_rudder_rate > max_rudder_rate_radps + 1e-9:
            failure_reason = "rudder_rate_limit_exceeded"
            break
        if max_cross_track > max_cross_track_m:
            failure_reason = "cross_track_limit_exceeded"
            break
        if math.hypot(goal[0] - state.x_m, goal[1] - state.y_m) <= goal_radius_m:
            reached_goal = True
            break

    if trajectory and all(
        math.isfinite(value)
        for value in (state.x_m, state.y_m, state.heading_rad)
    ):
        segment_index, progress_m, _closest, final_cross_track = project_onto_polyline(
            route,
            cumulative,
            (state.x_m, state.y_m),
            min_segment_index=segment_index,
        )
        max_cross_track = max(max_cross_track, final_cross_track)

    if not reached_goal and failure_reason is None:
        failure_reason = "simulation_timeout"
    if reached_goal and failure_reason is None and max_cross_track > max_cross_track_m:
        failure_reason = "cross_track_limit_exceeded"

    feasible = reached_goal and failure_reason is None
    geometry_metrics, point_geometry_metrics = measure_trajectory_geometry(
        trajectory, navigable_geometry
    )
    for trajectory_row, point_metrics in zip(
        trajectory, point_geometry_metrics, strict=True
    ):
        trajectory_row.update(point_metrics)

    result = {
        "candidate_id": candidate_id,
        "feasible": feasible,
        "failure_reason": failure_reason or "",
        "reached_goal": reached_goal,
        "simulation_time_s": simulation_time,
        "route_length_m": total_route_length,
        "actual_track_length_m": trajectory_length,
        "route_progress_m": progress_m,
        "unsafe_segment_length_m": unsafe_segment_length,  # legacy: accumulated until termination
        "route_outside_segment_length_m": 0.0,  # legacy: accumulated until termination
        **geometry_metrics,
        "max_cross_track_m": max_cross_track,
        "max_rudder_deg": math.degrees(max_rudder),
        "max_rudder_rate_deg_s": math.degrees(max_rudder_rate),
        "max_yaw_rate_radps": max_yaw_rate,
        "min_speed_mps": min_speed if math.isfinite(min_speed) else speed_mps,
        "max_speed_mps": max_speed,
        "min_legacy_unsigned_boundary_distance_m": min_legacy_unsigned_boundary_distance,
        "trajectory_points": len(trajectory),
        "final_east_m": state.x_m,
        "final_north_m": state.y_m,
    }
    return result, trajectory


def _write_outputs(
    output_dir: Path,
    results: list[dict[str, Any]],
    trajectories: list[list[dict[str, Any]]],
    *,
    metadata: dict[str, Any],
    frame,
    routes: dict[int, list[tuple[float, float]]],
) -> None:
    from shapely.geometry import LineString, mapping

    output_dir.mkdir(parents=True, exist_ok=True)
    summary_fields = list(results[0])
    with (output_dir / "route_feasibility.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=summary_fields)
        writer.writeheader()
        writer.writerows(results)

    trajectory_rows = [row for candidate in trajectories for row in candidate]
    trajectory_fields = list(trajectory_rows[0]) if trajectory_rows else []
    if trajectory_fields:
        with (output_dir / "mmg_trajectory_points.csv").open(
            "w", newline="", encoding="utf-8"
        ) as stream:
            writer = csv.DictWriter(stream, fieldnames=trajectory_fields)
            writer.writeheader()
            writer.writerows(trajectory_rows)

    features = []
    for result, trajectory in zip(results, trajectories):
        if len(trajectory) < 2:
            continue
        coordinates = []
        for point in trajectory:
            longitude, latitude, _ = frame.enu_to_geodetic(
                point["east_m"], point["north_m"]
            )
            coordinates.append([float(longitude), float(latitude)])
        features.append(
            {
                "type": "Feature",
                "properties": {
                    "candidate_id": result["candidate_id"],
                    "feasible": result["feasible"],
                    "failure_reason": result["failure_reason"],
                    "simulation_time_s": result["simulation_time_s"],
                    "max_cross_track_m": result["max_cross_track_m"],
                    "unsafe_segment_length_m": result["unsafe_segment_length_m"],
                    "min_signed_buffer_clearance_m": result["min_signed_buffer_clearance_m"],
                    "max_outside_excursion_depth_m": result["max_outside_excursion_depth_m"],
                    "total_unsafe_segment_length_m": result["total_unsafe_segment_length_m"],
                },
                "geometry": mapping(LineString(coordinates)),
            }
        )
    (output_dir / "mmg_trajectories.geojson").write_text(
        json.dumps(
            {"type": "FeatureCollection", "features": features},
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )

    metadata["results"] = results
    metadata["feasible_route_count"] = sum(bool(row["feasible"]) for row in results)
    metadata["infeasible_route_count"] = len(results) - metadata["feasible_route_count"]
    (output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(10, 9))
    for candidate_id, route in routes.items():
        axis.plot(
            [point[0] for point in route],
            [point[1] for point in route],
            linestyle="--",
            linewidth=0.8,
            alpha=0.35,
            label=f"Route {candidate_id}",
        )
    for result, trajectory in zip(results, trajectories):
        if len(trajectory) < 2:
            continue
        axis.plot(
            [point["east_m"] for point in trajectory],
            [point["north_m"] for point in trajectory],
            linewidth=1.4,
            label=f"MMG {result['candidate_id']} ({'pass' if result['feasible'] else 'fail'})",
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("East (m)")
    axis.set_ylabel("North (m)")
    axis.set_title("Continuous MMG route-following feasibility screen")
    axis.grid(True, alpha=0.2)
    axis.legend(loc="best", fontsize=7, ncol=2)
    axis.text(
        0.01,
        0.01,
        "KVLCC2_L64 benchmark only; Kartverket ENC CC BY 4.0; offline research simulation",
        transform=axis.transAxes,
        fontsize=7,
    )
    figure.tight_layout()
    figure.savefig(output_dir / "mmg_route_feasibility.png", dpi=160)
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enc-output-dir", type=Path, default=Path("results/enc_route_smoke"))
    parser.add_argument("--output-dir", type=Path, default=Path("results/mmg_route_feasibility"))
    parser.add_argument("--preset", choices=["KVLCC2_L64"], default="KVLCC2_L64")
    parser.add_argument("--speed-mps", type=float, default=3.568)
    parser.add_argument("--initial-heading-offset-deg", type=float, default=0.0)
    parser.add_argument("--heading-kp", type=float, default=0.8)
    parser.add_argument("--yaw-rate-kd", type=float, default=1.5)
    parser.add_argument("--dt-s", type=float, default=0.5)
    parser.add_argument("--max-duration-s", type=float, default=1200.0)
    parser.add_argument("--lookahead-m", type=float, default=150.0)
    parser.add_argument("--goal-radius-m", type=float, default=75.0)
    parser.add_argument("--max-cross-track-m", type=float, default=75.0)
    parser.add_argument("--max-rudder-deg", type=float, default=35.0)
    parser.add_argument("--max-rudder-rate-deg-s", type=float, default=5.14296)
    parser.add_argument("--max-yaw-rate-radps", type=float, default=0.05)
    parser.add_argument("--min-speed-mps", type=float, default=1.0)
    parser.add_argument("--max-speed-mps", type=float, default=5.5)
    parser.add_argument("--max-candidates", type=int, default=10)
    parser.add_argument(
        "--candidate-ids",
        type=_parse_candidate_ids,
        help="Optional comma-separated explicit route IDs; overrides --max-candidates",
    )
    args = parser.parse_args()

    numeric = (
        args.speed_mps,
        args.initial_heading_offset_deg,
        args.heading_kp,
        args.yaw_rate_kd,
        args.dt_s,
        args.max_duration_s,
        args.lookahead_m,
        args.goal_radius_m,
        args.max_cross_track_m,
        args.max_rudder_deg,
        args.max_rudder_rate_deg_s,
        args.max_yaw_rate_radps,
        args.min_speed_mps,
        args.max_speed_mps,
    )
    if not all(math.isfinite(value) for value in numeric):
        parser.error("All numeric parameters must be finite")
    if args.speed_mps <= 0 or args.dt_s <= 0 or args.max_duration_s <= 0:
        parser.error("Speed, time step and maximum duration must be positive")
    if not -180.0 <= args.initial_heading_offset_deg <= 180.0:
        parser.error("Initial heading offset must be within [-180, 180] degrees")
    if args.heading_kp < 0 or args.yaw_rate_kd < 0:
        parser.error("Controller gains must be non-negative")
    if args.lookahead_m <= 0 or args.goal_radius_m <= 0 or args.max_cross_track_m <= 0:
        parser.error("Lookahead, goal radius and cross-track limit must be positive")
    if args.max_rudder_deg <= 0 or args.max_rudder_rate_deg_s <= 0:
        parser.error("Rudder angle and rudder-rate limits must be positive")
    if args.max_yaw_rate_radps <= 0 or args.min_speed_mps < 0:
        parser.error("Yaw-rate limit must be positive and minimum speed non-negative")
    if args.max_speed_mps <= args.min_speed_mps:
        parser.error("Maximum speed must exceed minimum speed")
    if not args.min_speed_mps <= args.speed_mps <= args.max_speed_mps:
        parser.error("Initial speed must lie within the configured speed bounds")
    if args.max_candidates < 1:
        parser.error("max-candidates must be positive")

    enc_dir = args.enc_output_dir.expanduser().resolve()
    points_csv = enc_dir / "route_points.csv"
    metadata_path = enc_dir / "metadata.json"
    geometry_path = enc_dir / "navigable_water_enu.wkb"
    for path in (points_csv, metadata_path, geometry_path):
        if not path.is_file():
            parser.error(f"Required ENC route artifact is missing: {path}")

    try:
        from shapely import from_wkb
        from shipnav.geospatial.coordinate_transform import LocalENUFrame
    except ImportError as exc:
        raise SystemExit("Install the pinned geospatial extras before running MMG route screening") from exc

    enc_metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    navigable_geometry = from_wkb(geometry_path.read_bytes())
    if navigable_geometry.is_empty or not navigable_geometry.is_valid:
        raise RuntimeError("Buffered navigable geometry is empty or invalid")
    candidates = _load_candidates(points_csv)
    if args.candidate_ids is not None:
        missing_ids = set(args.candidate_ids) - set(candidates)
        if missing_ids:
            parser.error(f"Requested candidate IDs are absent from ENC routes: {sorted(missing_ids)}")
        candidate_items = [(candidate_id, candidates[candidate_id]) for candidate_id in args.candidate_ids]
    else:
        candidate_items = list(candidates.items())[: args.max_candidates]
    initial_heading = float(enc_metadata["initial_heading_enu_rad"])
    if not math.isfinite(initial_heading):
        raise ValueError("ENC metadata initial heading must be finite")
    initial_heading = wrap_angle_rad(
        initial_heading + math.radians(args.initial_heading_offset_deg)
    )

    adapter = PymaneuveringAdapter.from_preset(args.preset)
    backend = adapter.backend
    rudder_limit_rad = math.radians(args.max_rudder_deg)
    max_rudder_rate_radps = math.radians(args.max_rudder_rate_deg_s)
    controller = PymaneuveringColavController(
        backend,
        rudder_limit_rad=rudder_limit_rad,
        propeller_rps_min=0.0,
        propeller_rps_max=max(6.0, float(backend.nps_from_u(args.speed_mps)) + 0.5),
        heading_kp=args.heading_kp,
        yaw_rate_kd=args.yaw_rate_kd,
    )

    results: list[dict[str, Any]] = []
    trajectories: list[list[dict[str, Any]]] = []
    for candidate_id, route in candidate_items:
        result, trajectory = _simulate_candidate(
            candidate_id,
            route,
            adapter=adapter,
            controller=controller,
            navigable_geometry=navigable_geometry,
            initial_heading_enu_rad=initial_heading,
            speed_mps=args.speed_mps,
            dt_s=args.dt_s,
            max_duration_s=args.max_duration_s,
            lookahead_m=args.lookahead_m,
            goal_radius_m=args.goal_radius_m,
            max_cross_track_m=args.max_cross_track_m,
            max_rudder_rad=rudder_limit_rad,
            max_rudder_rate_radps=max_rudder_rate_radps,
            max_yaw_rate_radps=args.max_yaw_rate_radps,
            min_speed_mps=args.min_speed_mps,
            max_speed_mps=args.max_speed_mps,
        )
        results.append(result)
        trajectories.append(trajectory)
        print(
            f"candidate={candidate_id} feasible={result['feasible']} "
            f"reason={result['failure_reason'] or 'none'} "
            f"time_s={result['simulation_time_s']:.1f} "
            f"cross_track_m={result['max_cross_track_m']:.1f}"
        )

    origin = enc_metadata["local_enu_origin"]
    frame = LocalENUFrame(
        origin["longitude_deg"],
        origin["latitude_deg"],
        source_crs=enc_metadata["source_crs"],
    )
    metadata: dict[str, Any] = {
        "status": "completed",
        "preset": args.preset,
        "model": "pymaneuvering 2.0.1 real MMG pstep",
        "scale_note": "KVLCC2_L64 is a 1:5 KVLCC2 benchmark fixture, not the thesis target ship.",
        "initial_speed_mps": args.speed_mps,
        "initial_heading_enu_rad": initial_heading,
        "initial_heading_offset_deg": args.initial_heading_offset_deg,
        "time_step_s": args.dt_s,
        "max_duration_s": args.max_duration_s,
        "lookahead_m": args.lookahead_m,
        "goal_radius_m": args.goal_radius_m,
        "hard_limits": {
            "max_rudder_deg": args.max_rudder_deg,
            "max_rudder_rate_deg_s": args.max_rudder_rate_deg_s,
            "max_yaw_rate_radps": args.max_yaw_rate_radps,
            "min_speed_mps": args.min_speed_mps,
            "max_speed_mps": args.max_speed_mps,
            "max_cross_track_m": args.max_cross_track_m,
            "buffered_safe_water_geometry": str(geometry_path.name),
        },
        "controller": {
            "type": "PymaneuveringColavController",
            "heading_kp": args.heading_kp,
            "yaw_rate_kd": args.yaw_rate_kd,
            "speed_kp": 0.15,
            "speed_ki": 0.01,
            "rudder_slew_rate_limiter": "enabled",
        },
        "enc_run_metadata": str(metadata_path.name),
        "selected_candidate_ids": [candidate_id for candidate_id, _ in candidate_items],
        "versions": {
            "pymaneuvering": _package_version("pymaneuvering"),
            "numpy": _package_version("numpy"),
            "shapely": _package_version("shapely"),
        },
        "scope_notes": [
            "This is static-chart route following with a deterministic baseline controller.",
            "Each candidate is simulated from its first grid-cell centre with the ENC scenario initial heading plus the configured sensitivity offset.",
            "The complete recorded centreline is checked against the already-buffered safe-water polygon.",
            "Signed clearance is positive inside, zero on the boundary and negative outside; the legacy unsigned distance is retained only for traceability.",
            "Outside length is exact for sampled straight chords; maximum excursion depth is sampled at no more than 0.25 m spacing.",
            "The recorded interval ends at the first hard failure or normal stop; cumulative unsafe length/duration do not extrapolate beyond termination.",
            "The buffer uses the KVLCC2_L64 circumscribed hull plus margin; it is not an oriented swept-hull model.",
            "No dynamic target ships, COLREGs, wind/current, tide, squat or dynamic UKC are included.",
            "Passing this screen is not a real-vessel safety or physical-validation certificate.",
        ],
    }
    _write_outputs(
        args.output_dir.expanduser().resolve(),
        results,
        trajectories,
        metadata=metadata,
        frame=frame,
        routes=dict(candidate_items),
    )
    feasible_count = sum(bool(result["feasible"]) for result in results)
    summary = {
        "status": "completed",
        "candidate_count": len(results),
        "feasible_count": feasible_count,
        "infeasible_count": len(results) - feasible_count,
        "output_dir": str(args.output_dir),
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
