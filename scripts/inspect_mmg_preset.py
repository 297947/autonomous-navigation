#!/usr/bin/env python3
"""Inspect a pymaneuvering MMG benchmark preset without running a maneuvering trial."""
from __future__ import annotations

import argparse
import json
from dataclasses import asdict, is_dataclass
from importlib.metadata import PackageNotFoundError, version
from math import isfinite
from pathlib import Path
from typing import Any

import numpy as np

from shipnav.ship_model.upstream_patches import (
    PYMANEUVERING_PATCH_ID,
    apply_installed_pymaneuvering_patches,
)


def package_version(name: str) -> str:
    try:
        return version(name)
    except PackageNotFoundError:
        return "unknown"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--preset",
        choices=["KVLCC2_FULL", "KVLCC2_L64"],
        required=True,
        help="Explicit pymaneuvering benchmark preset; neither preset is the thesis target ship.",
    )
    parser.add_argument(
        "--speed-mps",
        type=float,
        default=None,
        help="Optional calm-water initial surge speed for a propeller-rate equilibrium estimate [m/s].",
    )
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    if args.speed_mps is not None and (
        not isfinite(args.speed_mps) or args.speed_mps <= 0
    ):
        parser.error("--speed-mps must be finite and positive.")

    try:
        patch_status = apply_installed_pymaneuvering_patches()
        from pymaneuvering import VTYPE, Vessel
    except ImportError:
        parser.error(
            "pymaneuvering is not installed. Run "
            "`uv sync --extra pymaneuvering` in the project environment."
        )

    backend = Vessel(new_from=getattr(VTYPE, args.preset))
    vessel = backend.vessel
    parameters: dict[str, Any] = (
        asdict(vessel) if is_dataclass(vessel) else vars(vessel)
    )

    summary: dict[str, Any] = {
        "preset": args.preset,
        "pymaneuvering_version": package_version("pymaneuvering"),
        "local_upstream_patches": [PYMANEUVERING_PATCH_ID],
        "upstream_patch_status": patch_status,
        "scale_warning": (
            "64 m, 1:5 scale KVLCC2 model; not the full-scale ship and not the thesis target ship."
            if args.preset == "KVLCC2_L64"
            else "320 m full-scale KVLCC2 benchmark; not the thesis target ship."
        ),
        "principal_particulars": {
            name: getattr(vessel, name, None)
            for name in ("Lpp", "B", "d", "displ", "rho", "D_p", "A_R", "x_G")
        },
        "pymaneuvering_rudder_arm_assumption": {
            "x_R_over_Lpp": -0.5,
            "source": "The inspected pymaneuvering MMG yaw-moment equation hard-codes (-0.5*Lpp + a_H*x_H).",
            "compatibility_note": "The paired ShipMMG mapping must use x_R/Lpp=-0.5 unless the upstream pymaneuvering equation is modified.",
        },
        "all_vessel_parameters": parameters,
    }

    if args.speed_mps is not None:
        nps = float(backend.nps_from_u(args.speed_mps))
        if not isfinite(nps) or nps <= 0:
            parser.error("pymaneuvering nps_from_u returned a non-positive or non-finite value.")
        derivatives = np.asarray(
            backend.dynamics(
                X=np.asarray([args.speed_mps, 0.0, 0.0], dtype=float),
                psi=0.0,
                delta=0.0,
                h=None,
                nps=nps,
                fl_psi=0.0,
                fl_vel=0.0,
                w_vel=0.0,
                beta_w=0.0,
            ),
            dtype=float,
        )
        if derivatives.size != 3 or not np.all(np.isfinite(derivatives)):
            parser.error("pymaneuvering returned invalid calm-water equilibrium derivatives.")
        summary["calm_water_equilibrium_estimate"] = {
            "initial_surge_speed_mps": args.speed_mps,
            "estimated_propeller_rps": nps,
            "surge_acceleration_residual_mps2": float(derivatives.reshape(-1)[0]),
            "full_derivative_uvr_mps2_radps2": derivatives.reshape(-1).tolist(),
            "note": "nps_from_u is an equilibrium estimate from pymaneuvering; record the selected speed condition and independently validate it.",
        }

    rendered = json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n", encoding="utf-8")
        print(f"Preset inspection written to {args.output}")
    else:
        print(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
