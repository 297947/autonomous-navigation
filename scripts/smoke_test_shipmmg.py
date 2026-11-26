#!/usr/bin/env python3
"""Run one real ShipMMG step from an explicitly supplied, complete parameter YAML."""
from __future__ import annotations

import argparse
from math import isfinite, radians
from pathlib import Path

import yaml

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.shipmmg_adapter import ShipMMGAdapter


def require_complete(mapping: dict, name: str) -> dict:
    missing = [key for key, value in mapping.items() if value is None]
    if missing:
        raise ValueError(f"{name} has unset fields: {', '.join(missing)}")
    return mapping


def validate_rudder_arm(basic_parameters: dict, x_R_over_Lpp: float | None) -> None:
    """Check that the explicit non-dimensional rudder arm matches the metre-valued x_R."""
    if x_R_over_Lpp is None or not isfinite(float(x_R_over_Lpp)):
        raise ValueError("Set a finite shipmmg_x_R_over_Lpp in the parameter file.")
    L_pp = float(basic_parameters["L_pp"])
    x_R = float(basic_parameters["x_R"])
    expected_x_R = float(x_R_over_Lpp) * L_pp
    tolerance = max(1e-8, abs(expected_x_R) * 1e-8)
    if abs(x_R - expected_x_R) > tolerance:
        raise ValueError(
            f"shipmmg_basic_params.x_R={x_R} m does not match "
            f"shipmmg_x_R_over_Lpp*L_pp={expected_x_R} m."
        )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True, help="Complete ship parameter YAML with rho, coordinate convention, and all MMG coefficients.")
    parser.add_argument("--speed-mps", type=float, required=True)
    parser.add_argument("--propeller-rps", type=float, required=True)
    parser.add_argument("--rudder-deg", type=float, default=0.0)
    parser.add_argument("--dt-s", type=float, default=1.0)
    args = parser.parse_args()

    if not isfinite(args.speed_mps) or args.speed_mps <= 0:
        parser.error("--speed-mps must be finite and positive.")
    if not isfinite(args.propeller_rps) or args.propeller_rps < 0:
        parser.error("--propeller-rps must be finite and non-negative.")
    if not isfinite(args.rudder_deg):
        parser.error("--rudder-deg must be finite.")
    if not isfinite(args.dt_s) or args.dt_s <= 0:
        parser.error("--dt-s must be finite and positive.")
    if not args.config.is_file():
        parser.error(f"Configuration file does not exist: {args.config}")

    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        parser.error("Configuration file must contain a YAML mapping.")
    convention = config.get("shipmmg_coordinate_convention")
    if convention not in {"enu", "ne"}:
        parser.error("Set shipmmg_coordinate_convention to 'enu' or 'ne' after validating axes/signs.")
    rho = config.get("shipmmg_rho_kg_m3")
    if rho is None or not isfinite(float(rho)) or float(rho) <= 0:
        parser.error("Set a finite positive shipmmg_rho_kg_m3 in the parameter file.")
    basic = require_complete(config["shipmmg_basic_params"], "shipmmg_basic_params")
    maneuvering = require_complete(config["shipmmg_maneuvering_params"], "shipmmg_maneuvering_params")
    validate_rudder_arm(basic, config.get("shipmmg_x_R_over_Lpp"))

    adapter = ShipMMGAdapter.from_parameter_dicts(
        basic,
        maneuvering,
        coordinate_convention=convention,
        rho_kg_m3=float(rho),
    )
    initial = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=args.speed_mps, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    result = adapter.step(
        initial,
        rudder_angle_rad=radians(args.rudder_deg),
        propeller_rps=args.propeller_rps,
        time_step_s=args.dt_s,
    )
    print(f"x_R/Lpp={float(config['shipmmg_x_R_over_Lpp']):.6f}")
    print(result.model_dump_json(indent=2))
    print("NOTE: run the upstream turning-circle benchmark and validate rudder/yaw signs before experiments.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
