# Integration decisions

## Core architecture

The main project is Python 3.11. The canonical project frame is ENU: x=East, y=North, heading counter-clockwise from East; velocities are m/s, angles rad, time seconds. COLAV Simulator and pymaneuvering use NE ordering with clockwise heading and starboard-positive sway/yaw. Convert only at adapter boundaries.

## MMG backends

ShipMMG and pymaneuvering are alternatives, not two models to run simultaneously as the production plant.

- `ShipMMGAdapter` uses the upstream batch ODE API `simulate_mmg_3dof` for a short constant-control interval. It does not expose the pymaneuvering wind/current interface; the adapter rejects environmental forcing rather than silently ignoring it.
- `PymaneuveringAdapter` uses the upstream v2.0.1 `Vessel.pstep` API and supports current, wind, and water-depth inputs. Directions supplied to `PymaneuveringEnvironment.from_enu()` are converted to the upstream global NE angular convention.
- The pymaneuvering `KVLCC2_L64` preset is a 64 m, 1:5 scale model of a 320 m KVLCC2. `KVLCC2_FULL` is the 320 m benchmark. Neither is the thesis target ship. Use them only for software/benchmark checks; use `from_custom_mmg_vessel()` or calibrated parameters from the target vessel for thesis experiments.

## COLAV Simulator bridge

The upstream `Ship` class requires a model, controller, and planner with matching dimensions. Its `IController` returns three inputs by default, while a single-rudder/single-propeller MMG model has two controls. Therefore the project provides a dedicated `PymaneuveringColavController` returning `[rudder_angle, propeller_rps]`, paired with `PymaneuveringColavModel` returning matching two-input bounds. `ColavShipModelParams` must be explicitly supplied with vessel geometry, speed limits, and turn-rate limits before creating the actual `IModel` subclass. Do not inherit generic limits from a benchmark vessel.

The COLAV planner bridge implements the `ICOLAV` method shape and converts the planner's ENU `ShipState` outputs back to COLAV NE reference arrays (9 x N). COLAV wind/current `DisturbanceData` is converted to ENU `EnvironmentState` for the project planner, while the MMG model adapter passes the same global NE directions directly to pymaneuvering. This structural bridge has local tests; a complete upstream `Simulator.run()` scenario remains pending because the optional COLAV package, ENC data, and runtime dependencies are not installed in this environment.

## Other projects

- CORALL is kept as an independent benchmark because it has its own simulation loop and LLM decision interface. The copied risk-score adaptation is MIT-attributed in `docs/THIRD_PARTY_NOTICES.md`. Its upstream thresholds are expressed in nautical miles and hours; the project adapter explicitly converts SI inputs. The upstream simulation loop passes its internally computed values without those conversions, so the adapter is a unit-normalized variant, not byte-for-byte reproduction.
- MPAPF is MATLAB code with Optimization Toolbox and Global Optimization Toolbox requirements; it remains a sidecar.
- RLMPC directly implements COLAV's `ICOLAV`, but needs Acados and additional pinned dependencies. Keep it in its own environment; it is an anti-grounding/trajectory-tracking baseline, not automatically a drop-in replacement for the thesis MMG dynamic collision-avoidance MPC.
- Autonomous Ship Navigation has no LICENSE file at the pinned revision. Do not copy or redistribute its code unless the owner provides a license or written permission. The project can be cited as a public research reference, but its implementation is not included.
- LangGraph coordinates the project-owned deterministic tools; it does not replace route search, collision checking, or MPC.


## COLAV packaging workaround (2026-11-26)

The pinned COLAV Simulator 1.0.0 revision fails a standard Hatchling wheel build because its wheel configuration includes the `colav_simulator` package both through `only-include` and an identical `force-include` entry. The project preserves the upstream commit and MIT license and configures that dependency as an editable Git source in `pyproject.toml`. This avoids altering upstream algorithm code and allows the upstream package path resolver to use the source checkout's config, scenarios and data directories. Real Simulator execution remains pending until the editable install and end-to-end smoke run pass.
