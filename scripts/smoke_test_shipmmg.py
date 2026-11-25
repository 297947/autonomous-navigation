#!/usr/bin/env python3
"""Run one ShipMMG step from an explicitly supplied parameter YAML."""
from __future__ import annotations

import argparse
from math import radians
from pathlib import Path

import yaml

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.shipmmg_adapter import ShipMMGAdapter


def require_complete(mapping: dict, name: str) -> dict:
    missing = [key for key, value in mapping.items() if value is None]
    if missing:
        raise ValueError(f"{name} has unset fields: {', '.join(missing)}")
    return mapping


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=Path("configs/ship_parameters.yaml"))
    parser.add_argument("--speed", type=float, default=3.0)
    parser.add_argument("--propeller-rps", type=float, required=True)
    parser.add_argument("--rudder-deg", type=float, default=0.0)
    parser.add_argument("--dt", type=float, default=1.0)
    args = parser.parse_args()

    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    convention = config.get("shipmmg_coordinate_convention")
    if convention not in {"enu", "ne"}:
        raise ValueError("Set shipmmg_coordinate_convention to 'enu' or 'ne' after validating axes/signs.")
    basic = require_complete(config["shipmmg_basic_params"], "shipmmg_basic_params")
    maneuvering = require_complete(config["shipmmg_maneuvering_params"], "shipmmg_maneuvering_params")

    adapter = ShipMMGAdapter.from_parameter_dicts(
        basic, maneuvering, coordinate_convention=convention
    )
    initial = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=args.speed, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    result = adapter.step(
        initial,
        rudder_angle_rad=radians(args.rudder_deg),
        propeller_rps=args.propeller_rps,
        time_step_s=args.dt,
    )
    print(result.model_dump_json(indent=2))
    print("NOTE: run the upstream turning-circle benchmark and validate rudder/yaw signs before experiments.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
