# Integration status (2026-11-25)

## Main project modules

| Component | Status | Evidence / boundary |
|---|---|---|
| NetworkX A* and Yen K | Implemented and locally tested | `global_planner/graph_search.py`; Yen uses NetworkX `shortest_simple_paths` |
| Heading-constrained global search | Implemented and locally tested | `global_planner/heading_graph.py`; discrete heading bins approximate turn limits and still require MMG feasibility checks |
| Occupancy-grid graph conversion | Implemented and locally tested | `global_planner/occupancy.py`; non-negative risk cost and diagonal corner-cut prevention |
| DCPA/TCPA | Implemented and locally tested | `local_planner/cpa.py`; constant-relative-velocity screening calculation |
| CORALL-style risk score | Adapted and locally tested | `local_planner/corall_risk.py`; SI-to-nautical-mile/hour conversion is explicit and differs from raw upstream simulation unit handling |
| pymaneuvering v2.0.1 | Adapter and constructors implemented | `ship_model/pymaneuvering_adapter.py`; explicit preset, custom MMGVessel, and MinimalVessel calibration |
| ShipMMG 0.0.11 | Adapter implemented | `ship_model/shipmmg_adapter.py`; upstream batch ODE called over one constant-control interval; environmental forcing rejected explicitly |
| COLAV Simulator IModel | Structural MMG model adapter | `simulation/colav_model.py`; actual simulator use requires explicit vessel geometry, speed limits and yaw-rate limit |
| COLAV Simulator IController | Two-input rudder/propeller baseline controller | `simulation/colav_controller.py`; not a tuned autopilot; gains/actuator limits need target-vessel calibration |
| COLAV Simulator ICOLAV | Planner adapter | `simulation/colav_planner.py`; adapts project MPCPlanner output to COLAV NE 9xN reference arrays and passes wind/current data as ENU `EnvironmentState` |
| COLAV disturbance conversion | Implemented and locally tested | `simulation/disturbances.py`; converts COLAV NE directions to project ENU for planners and directly to pymaneuvering NE for MMG dynamics |
| LangGraph | Workflow source and routing tests | `agents/workflow.py`; optional package is not installed here, so graph compilation is pending |

## Important remaining algorithm gap

The project has **not yet integrated a production MMG-based MPC solver** for the thesis local-planning agent. `MPCPlanner` is currently an interface. RLMPC is available as an isolated Acados/ICOLAV baseline using its own COLAV-compatible model and dependency stack; MPAPF is an isolated MATLAB PSO-MPC/APF baseline. Neither is automatically equivalent to the thesis method that constrains local MPC with the selected target ship's MMG dynamics. This gap must be addressed before claiming the local avoidance method is complete.

## External upstream projects

Exact revisions and license checks are recorded in `configs/upstreams.json` and `docs/opensource_register.md`. Connected GitHub source inspection verified the relevant READMEs, API signatures, package metadata, pinned commit hashes and LICENSE files. The build container has not cloned or executed upstream projects. Current adapter tests use fake backends and therefore indicate **local contract-tested**, not upstream runtime-verified.

## Isolated baselines and exclusions

- **RLMPC**: direct COLAV `ICOLAV` implementation; Acados, CasADi, RRT bindings, PyTorch, ENC and a separate Python environment required. Its own COLAV dependency is pinned to a different revision than the main COLAV extra.
- **MPAPF**: MATLAB R2021a+ and Optimization/Global Optimization Toolboxes; runner provided.
- **CORALL**: MIT project; risk-score adaptation in core and full Imazu simulator runner in isolated environment.
- **Autonomous Ship Navigation**: no LICENSE file at the reviewed revision; excluded from source reuse.
- **MARITIME-LLM-DATASET**: license and data provenance not verified; excluded.
- **AI Captain**: paper reference; no official runnable public repository verified.
