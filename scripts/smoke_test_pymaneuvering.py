#!/usr/bin/env python3
"""Run a short real pymaneuvering MMG integration smoke test for an explicit benchmark preset."""
from __future__ import annotations

import argparse
from math import isfinite, radians

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preset", choices=["KVLCC2_FULL", "KVLCC2_L64"], default="KVLCC2_FULL")
    parser.add_argument("--speed-mps", type=float, required=True, help="Initial surge speed [m/s], selected from a documented reference condition.")
    parser.add_argument("--rudder-deg", type=float, default=0.0, help="Positive project rudder is port.")
    parser.add_argument("--dt-s", type=float, default=1.0)
    parser.add_argument("--steps", type=int, default=10)
    args = parser.parse_args()

    if not isfinite(args.speed_mps) or args.speed_mps <= 0:
        parser.error("--speed-mps must be finite and positive.")
    if not isfinite(args.dt_s) or args.dt_s <= 0 or args.steps < 1:
        parser.error("--dt-s must be finite and positive, and --steps must be >= 1.")
    if not isfinite(args.rudder_deg):
        parser.error("--rudder-deg must be finite.")

    adapter = PymaneuveringAdapter.from_preset(args.preset)
    backend = adapter.backend
    nps = float(backend.nps_from_u(args.speed_mps))
    if not isfinite(nps) or nps <= 0:
        parser.error("pymaneuvering nps_from_u returned a non-positive or non-finite propeller rate.")

    state = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=args.speed_mps, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    for _ in range(args.steps):
        state = adapter.step(
            state,
            rudder_angle_rad=radians(args.rudder_deg),
            propeller_rps=nps,
            time_step_s=args.dt_s,
        )

    print(f"preset={args.preset}")
    print(f"benchmark particulars: Lpp={backend.vessel.Lpp} m, B={backend.vessel.B} m, d={backend.vessel.d} m")
    print(f"nps={nps:.6f} rps; elapsed={args.steps * args.dt_s:.3f} s")
    print(state.model_dump_json(indent=2))
    print("NOTE: benchmark smoke test only; this is not the thesis target-ship parameter set.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
