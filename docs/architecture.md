# Architecture and interface contracts

## System roles

A single shared LLM model client may be used by three role-specialized agents:

1. Task agent: natural-language task -> validated `TaskConfig`.
2. Global-planning agent: task + ship/environment state -> candidate global routes and selected reference route.
3. Local-planning agent: current state + target ships + reference route -> local trajectory and recovery feedback.

LLM calls do not replace deterministic numerical modules. Route search, dynamics integration, CPA calculations, collision checks, constraint checks, and MPC optimization belong in deterministic code.

## Canonical state and coordinate conventions

The project canonical frame is local ENU:

- `x_m`: Easting in metres.
- `y_m`: Northing in metres.
- `heading_rad`: counter-clockwise from +East (positive x), wrapped to `[0, 2π)`.
- `surge_mps`: positive forward.
- `sway_mps`: positive to port (left of the bow).
- `yaw_rate_radps`: positive counter-clockwise.
- Project rudder input: positive to port (consistent with positive CCW yaw).
- Time is seconds; angular rates are rad/s.

The COLAV Simulator and pymaneuvering use a North-East (N,E) earth-fixed frame and a heading convention where zero points North and positive yaw is clockwise. ShipMMG documents x/y and azimuth but does not explicitly label geographic axes, so its adapter requires an explicit ENU/NE convention. Adapters explicitly convert:
- `(E, N) <-> (N, E)`;
- `heading_ENU = π/2 - heading_NE`;
- lateral velocity and yaw-rate signs are inverted.

Never pass longitude/latitude directly to metric path planners. Convert geodetic coordinates to a local metric frame first.

## Third-party boundaries

- `ShipDynamicsModel`: project-level interface for a selected MMG backend.
- `PymaneuveringAdapter`: single-step MMG backend with optional environmental forcing.
- `ShipMMGAdapter`: batch ODE integration backend; one-step use is implemented by integrating a constant control over one time interval.
- `PymaneuveringColavModel`: structural adapter for the COLAV Simulator `IModel` contract.
- `ColavPlannerAdapter`: structural adapter for the COLAV Simulator `ICOLAV` contract.
- `MPCPlanner`: project-level interface for any MPC/NMPC implementation.
- `LLMClient`: provider-neutral model client boundary.
- `WorkflowState`: shared structured state exchanged by agents.

## Replanning logic

The local agent should return one of the explicit actions:
- `continue_local_avoidance`
- `restore_original_route`
- `adjust_return_trajectory`
- `global_replan`
- `review_task_constraints`

The route-recovery decision function is deterministic and independently testable.

## Third-party code policy

1. Clone upstream projects into `repos/`; do not copy their full source into `src/`.
2. Keep upstream code and dependencies isolated where needed.
3. Integrate through adapters and stable contracts.
4. Record exact upstream commit hashes after fetching.
5. Preserve LICENSE and citation requirements.
6. Do not integrate repositories without a verifiable license until permission is clarified.


## Occupancy-grid to NetworkX integration

`global_planner/grid_graph.py` converts a boolean occupancy grid into a metric ENU `DiGraph`. Grid cells are keyed by integer `(ix, iy)` indices and store cell-centre `x_m`/`y_m` attributes, so `GlobalPlanningAgent` and heading-expanded A*/Yen search can use the same graph. Diagonal corner cutting is blocked by default. The occupancy grid must already be generated from a chart/map source and use a lower-left origin with rows increasing North; raster formats with top-down rows require an explicit vertical flip during import.
