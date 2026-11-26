# Open-source reuse register

Status definitions:
- `source-reviewed`: repository files/API/manifest inspected through the connected GitHub source; no local upstream execution claim.
- `adapter-added`: a project adapter or wrapper exists; upstream runtime is still pending.
- `local-contract-tested`: project tests pass against fake/stub backends; this is not upstream runtime verification.
- `runtime-verified`: exact upstream revision cloned, upstream tests/example passed, and project integration test passed.
- `reference-only`: useful for comparison, but not copied or installed into the core project.
- `license-gated`: no license found or provenance not established; do not copy or redistribute source/data.

| Project | Exact revision / version | License | Role and integration | Current status |
|---|---|---|---|---|
| [ShipMMG](https://github.com/ShipMMG/shipmmg) | `b004dab9cbfcfd9543ad7e74b95570c6e8aa3c0e`, PyPI `0.0.11` | MIT | MMG 3DOF batch ODE solver; `ShipMMGAdapter` calls `simulate_mmg_3dof` for one constant-control interval | source-reviewed; adapter-added; local-contract-tested |
| [pymaneuvering](https://github.com/nikpau/pymaneuvering) | `fa732c558b6d2cbfced5583c60969140bfe4a630`, v2.0.1 | MIT | MMG `Vessel.pstep`, custom `MMGVessel` parameters, minimal-vessel calibration, wind/current/shallow-water options | source-reviewed; adapter-added; local-contract-tested |
| [NetworkX](https://github.com/networkx/networkx) | installed through project dependency range; record resolved version in `uv.lock` | BSD-3-Clause | A*, Yen K (`shortest_simple_paths`), heading-augmented graph search | local-contract-tested |
| [seacharts](https://github.com/trymte/seacharts) | `97cf289fcb0e891c53e6507ecee9827ff3b7acb1` | MIT | ENC/chart dependency pinned by COLAV Simulator | source-reviewed; dependency pin verified |
| [COLAV Simulator](https://github.com/ntnu-itk-autonomous-ship-lab/colav-simulator) | `a385e0fcbcf7b7de3edaada35d37dd63f2b027c2`, v1.0.0 | MIT | Multi-ship simulator; adapters for `IModel`, `IController`, `ICOLAV`; Python >=3.10,<3.12 | source-reviewed; adapter-added; local-contract-tested |
| [CORALL](https://github.com/Klins101/CORALL) | `0e302cfc73982b8efabff42ed3b58c5611f7f54a` | MIT | Risk-score baseline adapted with explicit SI-to-NM/hour conversion; full Imazu simulator stays isolated | source-reviewed; baseline adapted; local-contract-tested |
| [MPAPF](https://github.com/ZHIBO-HE/MPAPF-ship-collision-avoidance-method) | `fb8ecaafb4e1865b26e6de61793b756d9d6f943d` | MIT | MATLAB PSO-MPC/APF/COLREGs baseline; independent MATLAB sidecar | source-reviewed; sidecar runner added |
| [RLMPC](https://github.com/ntnu-itk-autonomous-ship-lab/rlmpc) | `73ef4b8cc3850a7a3b007ec14d18b962d134be34` | MIT | Acados NMPC / anti-grounding and trajectory tracking; direct COLAV `ICOLAV` implementation | source-reviewed; isolated runner and factory added |
| [LangGraph](https://github.com/langchain-ai/langgraph) | resolved version to be recorded in `uv.lock` | MIT | Shared-state graph and deterministic routing for the three specialist agents | workflow source and routing tests added; graph compilation awaits optional install |
| [Autonomous Ship Navigation](https://github.com/WilliamChidiac/automanous-ship-navigation) | `50070c7a8c05de129e33a5de1b74e5fbee0cbb26` | **No LICENSE file found** | Theta*/finite-turn-rate MPC paper reimplementation | license-gated; reference only; no code copied |
| [MARITIME-LLM-DATASET](https://github.com/papilipa666/MARITIME-LLM-DATASET) | not pinned | unverified | MARTIAN maritime dataset | license/provenance-gated; not fetched |
| AI Captain | paper DOI 10.1016/j.oceaneng.2025.121988 | n/a | conversational mission planning reference | no official runnable code repository verified |

## Runtime verification rule

Do not mark an upstream repository `runtime-verified` until all of the following are true:
1. The exact pinned commit is cloned and its LICENSE is retained.
2. The upstream's documented test or example runs in the target Python environment.
3. The local adapter integration test runs against that real upstream package.
4. The Python, dependency, OS, and commit versions are recorded in `docs/upstream-lock.json`.

The current container has no Git clone/download access. Connected GitHub source inspection was used to verify repository files and revisions, but upstream source projects have not been executed here. Local tests therefore remain contract tests only.


## Stage 1 benchmark additions (2026-11-26)

- `ShipMMGAdapter.from_pymaneuvering_adapter()` maps the same selected pymaneuvering vessel particulars and coefficient values into ShipMMG dataclasses. This enables paired input experiments but does not make the model equations identical.
- `scripts/run_mmg_comparison.py` runs straight-line, turning-circle and zig-zag schedules and replays identical rudder/propeller inputs on both backends.
- `src/shipnav/experiments/mmg_metrics.py` calculates path length, straight-line cross-track error, advance, transfer, tactical diameter, zig-zag overshoot and paired trajectory RMSE.
- `docs/mmg_stage1_protocol.md` defines the execution and acceptance protocol.
- These new additions have not yet been run against the real upstream packages because the current execution environment cannot resolve GitHub/PyPI DNS. Do not mark either backend runtime-verified until the Python 3.11 server run is complete.
