#!/usr/bin/env python3
"""Run a real COLAV Simulator + KVLCC2_L64 MMG route-following smoke scenario.

This is an integration smoke test, not a COLREGs avoidance or MPC benchmark.
It uses the upstream COLAV head-on ENC scenario and replaces own-ship's model,
controller and nominal guidance with the project's real pymaneuvering MMG bridge.
The second vessel remains the upstream scenario's independent target vessel.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import tempfile
from importlib.metadata import PackageNotFoundError, version
from math import radians
from pathlib import Path
from typing import Any

import numpy as np


def package_version(name: str) -> str | None:
    try:
        return version(name)
    except PackageNotFoundError:
        return None


def write_ship_csv(path: Path, records: list[dict[str, Any]], *, include_mmg_controls: bool) -> None:
    fieldnames = [
        "time_s",
        "north_m",
        "east_m",
        "heading_ne_rad",
        "surge_mps",
        "sway_starboard_mps",
        "yaw_rate_clockwise_radps",
        "rudder_rad",
        "propeller_rps",
        "reference_heading_ne_rad",
        "reference_speed_mps",
        "active",
    ]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for record in records:
            state = np.asarray(record["state"], dtype=float).reshape(-1)
            control = np.asarray(record["input"], dtype=float).reshape(-1)
            refs = np.asarray(record["references"], dtype=float).reshape(-1)
            writer.writerow(
                {
                    "time_s": float(record["timestamp"]),
                    "north_m": float(state[0]),
                    "east_m": float(state[1]),
                    "heading_ne_rad": float(state[2]),
                    "surge_mps": float(state[3]),
                    "sway_starboard_mps": float(state[4]),
                    "yaw_rate_clockwise_radps": float(state[5]),
                    "rudder_rad": (
                        float(control[0]) if include_mmg_controls and control.size == 2 else ""
                    ),
                    "propeller_rps": (
                        float(control[1]) if include_mmg_controls and control.size == 2 else ""
                    ),
                    "reference_heading_ne_rad": float(refs[2]) if refs.size >= 3 else "",
                    "reference_speed_mps": float(np.hypot(refs[3], refs[4])) if refs.size >= 5 else "",
                    "active": bool(record["active"]),
                }
            )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preset", choices=["KVLCC2_L64"], default="KVLCC2_L64")
    parser.add_argument("--speed-mps", type=float, default=3.568)
    parser.add_argument("--duration-s", type=float, default=40.0)
    parser.add_argument("--dt-s", type=float, default=0.5)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--initial-heading-deg", type=float, default=60.0)
    parser.add_argument(
        "--expected-rudder-sign",
        choices=["negative", "positive"],
        default="negative",
        help="Require the rudder and yaw-rate response to have this sign.",
    )
    parser.add_argument("--output-dir", type=Path, default=Path("results/colav_mmg_smoke"))
    args = parser.parse_args()

    if not np.isfinite(args.speed_mps) or args.speed_mps <= 0:
        parser.error("--speed-mps must be finite and positive.")
    if not np.isfinite(args.duration_s) or args.duration_s <= 0:
        parser.error("--duration-s must be finite and positive.")
    if not np.isfinite(args.dt_s) or args.dt_s <= 0:
        parser.error("--dt-s must be finite and positive.")
    if args.duration_s / args.dt_s < 4:
        parser.error("duration/dt must provide at least four simulation steps.")
    if not np.isfinite(args.initial_heading_deg) or not 0.0 <= args.initial_heading_deg < 360.0:
        parser.error("--initial-heading-deg must be finite and in [0, 360).")

    os.environ.setdefault("MPLBACKEND", "Agg")

    # Optional upstream imports are delayed so --help works in core CI.
    try:
        import matplotlib

        matplotlib.use("Agg")
        import colav_simulator.common.paths as dp
        import colav_simulator.core.colav.colav_interface as colav_interface
        from colav_simulator.core import guidances
        from colav_simulator.core.ship import Ship
        from colav_simulator.scenario_generator import ScenarioGenerator
        from colav_simulator.simulator import Config as SimulatorConfig
        from colav_simulator.simulator import Simulator
    except ImportError as exc:
        raise SystemExit(
            "COLAV upstream import failed: "
            f"{type(exc).__name__}: {exc}. "
            "Check the exact failing import and pinned package contents."
        ) from exc

    from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter
    from shipnav.simulation.colav_controller import PymaneuveringColavController
    from shipnav.simulation.colav_model import PymaneuveringColavModel

    class LOSReferencePlanner(colav_interface.ICOLAV):
        """Upstream LOS reference generator implementing the upstream ICOLAV contract."""

        def __init__(self) -> None:
            params = guidances.LOSGuidanceParams(
                K_p=0.035,
                K_i=0.0,
                pass_angle_threshold=90.0,
                R_a=25.0,
                max_cross_track_error_int=30.0,
            )
            self._los = guidances.LOSGuidance(params)
            self._references = np.zeros((9, 1), dtype=float)
            self._t_prev = 0.0
            self._initialized = False

        def reset(self) -> None:
            self._los.reset()
            self._references = np.zeros((9, 1), dtype=float)
            self._t_prev = 0.0
            self._initialized = False

        def plan(
            self,
            t: float,
            waypoints: np.ndarray,
            speed_plan: np.ndarray,
            ownship_state: np.ndarray,
            do_list: list,
            enc: Any = None,
            goal_state: np.ndarray | None = None,
            w: Any = None,
            **kwargs: Any,
        ) -> np.ndarray:
            del do_list, enc, goal_state, w, kwargs
            if not self._initialized:
                self._t_prev = float(t)
                self._initialized = True
            dt = max(0.0, float(t) - self._t_prev)
            self._references = self._los.compute_references(
                waypoints,
                speed_plan,
                times=None,
                xs=ownship_state,
                dt=dt,
            )
            self._t_prev = float(t)
            return self._references.copy()

        def get_current_plan(self) -> np.ndarray:
            return self._references.copy()

        def get_colav_data(self) -> dict[str, Any]:
            return {
                "nominal_trajectory_ne": self._references[:6, :].copy(),
                "planner": "COLAV upstream LOS reference baseline",
                "time_s": self._t_prev,
            }

        def plot_results(self, ax_map: Any, enc: Any, plt_handles: dict, **kwargs: Any) -> dict:
            del ax_map, enc, kwargs
            return plt_handles

    scenario_source = dp.scenarios / "head_on.yaml"
    if not scenario_source.is_file():
        raise SystemExit(f"Pinned COLAV head-on scenario is missing: {scenario_source}")

    import yaml

    scenario_config = yaml.safe_load(scenario_source.read_text(encoding="utf-8"))
    scenario_config["name"] = (
        f"shipnav_kvlcc2_colav_mmg_{args.expected_rudder_sign}_rudder_smoke"
    )
    scenario_config["t_end"] = float(args.duration_s)
    scenario_config["dt_sim"] = float(args.dt_s)
    scenario_config["n_episodes"] = 1
    scenario_config["n_random_ships"] = 1
    for ship_config in scenario_config["ship_list"][:2]:
        ship_config["csog_state"][2] = float(args.speed_mps)
        ship_config["speed_plan"] = [float(args.speed_mps)] * len(ship_config["speed_plan"])
    # Offset initial heading from the 45-degree nominal route to exercise one rudder
    # direction. Run once from 60 degrees (negative rudder) and once from 30 degrees
    # (positive rudder) to verify both actuator/yaw signs.
    scenario_config["ship_list"][0]["csog_state"][3] = float(args.initial_heading_deg)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="shipnav-colav-") as temp_dir:
        scenario_file = Path(temp_dir) / "head_on_mmg_smoke.yaml"
        scenario_file.write_text(
            yaml.safe_dump(scenario_config, sort_keys=False),
            encoding="utf-8",
        )
        generator = ScenarioGenerator(seed=args.seed)
        scenario_data = generator.generate(
            config_file=scenario_file,
            new_load_of_map_data=True,
            show_plots=False,
            save_scenario=False,
            n_episodes=1,
        )

    episode_list, _enc = scenario_data
    if not episode_list:
        raise RuntimeError("COLAV ScenarioGenerator produced no episode.")
    episode = episode_list[0]
    ship_list = episode["ship_list"]
    if len(ship_list) < 2:
        raise RuntimeError("Head-on scenario must contain own-ship and one target ship.")

    original_ownship = ship_list[0]
    adapter = PymaneuveringAdapter.from_preset(args.preset)
    backend = adapter.backend
    propeller_rps = float(backend.nps_from_u(args.speed_mps))
    if not np.isfinite(propeller_rps) or propeller_rps <= 0:
        raise RuntimeError("pymaneuvering returned an invalid equilibrium propeller rate.")

    rudder_limit_rad = radians(35.0)
    propeller_rps_max = max(6.0, propeller_rps + 0.5)
    max_speed_mps = max(5.5, args.speed_mps + 1.0)
    model_bridge = PymaneuveringColavModel.from_adapter(
        adapter,
        rudder_limit_rad=rudder_limit_rad,
        propeller_rps_min=0.0,
        propeller_rps_max=propeller_rps_max,
        max_speed_mps=max_speed_mps,
        max_turn_rate_radps=0.05,
    )
    controller_bridge = PymaneuveringColavController(
        backend,
        rudder_limit_rad=rudder_limit_rad,
        propeller_rps_min=0.0,
        propeller_rps_max=propeller_rps_max,
    )
    los_planner = LOSReferencePlanner()

    # Rebuild only own-ship with the real MMG IModel/IController. Keep the generated
    # target vessel, sensors, tracker, map and scenario timing unchanged.
    ownship = Ship(
        mmsi=original_ownship.mmsi,
        identifier=original_ownship.id,
        csog_state=np.asarray(original_ownship.csog_state, dtype=float),
        waypoints=np.asarray(original_ownship.waypoints, dtype=float),
        speed_plan=np.asarray(original_ownship.speed_plan, dtype=float),
        model=model_bridge.as_colav_model(),
        controller=controller_bridge.as_colav_controller(),
        sensors=original_ownship.sensors,
        tracker=original_ownship._tracker,
        colav=los_planner,
    )
    ship_list[0] = ownship

    simulator_config = SimulatorConfig.from_file(dp.simulator_config)
    simulator_config.verbose = False
    simulator_config.visualizer.matplotlib_backend = "Agg"
    simulator_config.visualizer.show_liveplot = False
    simulator_config.visualizer.show_results = False
    simulator_config.visualizer.save_result_figures = False
    simulator_config.visualizer.save_liveplot_animation = False
    simulator = Simulator(config=simulator_config)
    simulator.toggle_liveplot_visibility(False)
    results = simulator.run([scenario_data], terminate_on_collision_or_grounding=True)

    if not results or not results[0].get("episode_simdata_list"):
        raise RuntimeError("COLAV Simulator returned no episode data.")
    sim_frame = results[0]["episode_simdata_list"][0]["sim_data"]
    own_records = [item for item in sim_frame["Ship0"].tolist() if isinstance(item, dict)]
    target_records = [item for item in sim_frame["Ship1"].tolist() if isinstance(item, dict)]
    if len(own_records) < 4 or len(target_records) < 4:
        raise RuntimeError("Simulator returned too few own-ship/target-ship records.")

    own_states = np.asarray([record["state"] for record in own_records], dtype=float)
    target_states = np.asarray([record["state"] for record in target_records], dtype=float)
    own_controls = np.asarray([record["input"] for record in own_records], dtype=float)
    if own_states.shape[1] != 6 or target_states.shape[1] != 6:
        raise RuntimeError("COLAV simulator state output must have six elements per vessel.")
    if own_controls.shape[1] != 2:
        raise RuntimeError(
            f"Expected the two-actuator MMG controller [rudder,nps], got shape {own_controls.shape}."
        )
    if not np.all(np.isfinite(own_states)) or not np.all(np.isfinite(target_states)):
        raise RuntimeError("Non-finite state detected in COLAV/MMG simulation output.")
    if not np.all(np.isfinite(own_controls)):
        raise RuntimeError("Non-finite actuator command detected.")
    max_abs_rudder = float(np.max(np.abs(own_controls[:, 0])))
    max_abs_yaw_rate = float(np.max(np.abs(own_states[:, 5])))
    if max_abs_rudder > rudder_limit_rad + 1e-6:
        raise RuntimeError("MMG rudder command exceeded the configured limit.")
    if max_abs_rudder < radians(1.0):
        raise RuntimeError(
            "The smoke scenario did not exercise the rudder actuator; expected at least 1 degree."
        )
    if max_abs_yaw_rate < 1e-4:
        raise RuntimeError(
            "The MMG yaw-rate response remained zero; the rudder/dynamics path was not exercised."
        )
    heading_change = float(
        np.arctan2(
            np.sin(own_states[-1, 2] - own_states[0, 2]),
            np.cos(own_states[-1, 2] - own_states[0, 2]),
        )
    )
    sign_threshold = radians(1.0)
    if args.expected_rudder_sign == "negative":
        if np.max(own_controls[:, 0]) >= -sign_threshold:
            raise RuntimeError("Expected a negative rudder command, but positive/near-zero values occurred.")
        if np.max(own_states[:, 5]) >= 1e-4 or heading_change >= 0.0:
            raise RuntimeError("Negative rudder did not produce the expected negative yaw/heading response.")
    else:
        if np.min(own_controls[:, 0]) <= sign_threshold:
            raise RuntimeError("Expected a positive rudder command, but negative/near-zero values occurred.")
        if np.min(own_states[:, 5]) <= -1e-4 or heading_change <= 0.0:
            raise RuntimeError("Positive rudder did not produce the expected positive yaw/heading response.")
    if np.min(own_controls[:, 1]) < -1e-9 or np.max(own_controls[:, 1]) > propeller_rps_max + 1e-6:
        raise RuntimeError("MMG propeller command exceeded configured limits.")
    own_displacement = float(np.linalg.norm(own_states[-1, :2] - own_states[0, :2]))
    target_displacement = float(np.linalg.norm(target_states[-1, :2] - target_states[0, :2]))
    if own_displacement < 1.0 or target_displacement < 1.0:
        raise RuntimeError("At least one vessel did not advance during the COLAV simulation.")

    write_ship_csv(args.output_dir / "own_ship.csv", own_records, include_mmg_controls=True)
    # Ship1 is the upstream kinematic/Viknes target model, not a rudder-propeller MMG
    # vessel; leave the MMG-specific actuator columns blank rather than mislabel forces.
    write_ship_csv(args.output_dir / "target_ship.csv", target_records, include_mmg_controls=False)
    metadata = {
        "status": "passed",
        "scenario": "COLAV upstream head_on.yaml (modified speed/duration)",
        "scenario_seed": args.seed,
        "preset": args.preset,
        "scale_note": "KVLCC2_L64 is the 1:5 KVLCC2 benchmark model, not the thesis target ship.",
        "initial_speed_mps": args.speed_mps,
        "own_ship_initial_heading_deg": args.initial_heading_deg,
        "nominal_route_heading_deg": 45.0,
        "expected_rudder_sign": args.expected_rudder_sign,
        "equilibrium_propeller_rps_from_pymaneuvering": propeller_rps,
        "rudder_limit_rad": rudder_limit_rad,
        "propeller_rps_max": propeller_rps_max,
        "duration_requested_s": args.duration_s,
        "dt_s": args.dt_s,
        "own_ship_records": len(own_records),
        "target_ship_records": len(target_records),
        "own_ship_displacement_m": own_displacement,
        "target_ship_displacement_m": target_displacement,
        "own_ship_max_abs_rudder_rad": max_abs_rudder,
        "own_ship_max_abs_yaw_rate_radps": max_abs_yaw_rate,
        "own_ship_heading_change_rad": heading_change,
        "own_ship_final_state_ne": own_states[-1].tolist(),
        "target_ship_final_state_ne": target_states[-1].tolist(),
        "versions": {
            "colav-simulator": package_version("colav-simulator"),
            "seacharts": package_version("seacharts"),
            "pymaneuvering": package_version("pymaneuvering"),
            "numpy": package_version("numpy"),
            "scipy": package_version("scipy"),
        },
        "scope": (
            "Real upstream Simulator.run() + real pymaneuvering MMG model and "
            "two-actuator controller + upstream LOS reference generation with "
            "measured rudder/yaw response in the requested sign direction. "
            "This is not a collision-avoidance/MPC/COLREGs validation."
        ),
    }
    (args.output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print("PASS: real COLAV Simulator.run() completed with a pymaneuvering MMG own-ship and moving target ship.")
    print(f"own_ship_records={len(own_records)} target_ship_records={len(target_records)}")
    print(f"propeller_rps={propeller_rps:.6f} own_ship_displacement_m={own_displacement:.3f}")
    print(f"results={args.output_dir}")
    print("LIMIT: LOS route-following smoke only; no dynamic collision avoidance or MPC claim.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
