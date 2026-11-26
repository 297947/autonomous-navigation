# Local validation report

Date: 2026-11-25  
Project version: 0.5.0  
Python runtime used for local checks: 3.13.5 (project and target server environment: Python 3.11)

## Executed local checks

| Check | Result |
|---|---|
| Python syntax compilation | Passed; 67 Python files scanned |
| `pyproject.toml` parsing | Passed; version 0.4.0 and seven optional extras parsed |
| Unit tests | Passed; 55 tests |
| Demo script | Passed |
| Upstream fetch script (`--dry-run`) | Passed; prints exact pinned commits |
| Upstream status checker | Passed; correctly reports no local upstream checkouts and marks license-gated projects |
| CORALL/MPAPF/RLMPC runner CLI help | Passed |
| ShipMMG/pymaneuvering smoke-test CLI help | Passed |

## Unit-test output

```text
55 passed
```

## Demo output

```text
A* best route: ['A', 'B', 'D']
Yen candidates: [['A', 'B', 'D'], ['A', 'C', 'D'], ['A', 'E', 'D']]
Diverse candidates: [['A', 'B', 'D'], ['A', 'C', 'D'], ['A', 'E', 'D']]
CPA: TCPA=200.0s, DCPA=100.0m
```

## External runtime availability in this build container

| Package | Installed here? |
|---|---:|
| ShipMMG | No |
| pymaneuvering | No |
| COLAV Simulator | No |
| LangGraph | No |
| CasADi | Yes |
| RLMPC / Acados stack | No |

The connected GitHub integration was used to inspect the pinned upstream source files, API definitions, package manifests, commits and LICENSE files. It does not make the upstream packages available inside this local Python runtime. No external repository was cloned or executed.

## Not yet verified

- Real ShipMMG straight-line, turning-circle and zig-zag execution.
- Real pymaneuvering pstep benchmark execution and target-ship parameter validation.
- COLAV Simulator `Simulator.run()` end-to-end with the custom two-input MMG model/controller and an ENC scenario.
- LangGraph StateGraph compilation with the installed optional package.
- Full CORALL simulation, RLMPC/Acados example and MPAPF/MATLAB run.
- Production MMG-based MPC solver for the thesis local avoidance agent.
- Python 3.11 test run. The local tests were executed under Python 3.13.5; rerun on the target Python 3.11 server after environment installation.

## Interpretation

Local tests establish correctness of the tested project code paths and adapter contracts only. Do not mark an upstream project `runtime-verified` until its exact pinned commit is cloned, its own documented example/test passes, and the corresponding integration test passes in the target Python 3.11 environment.


## GitHub repository upload acceptance

Repository: https://github.com/297947/autonomous-navigation  
Visibility: Private  
Branch: `main`  
Project snapshot commit: `d471102d5b1b41a81bd68deb5f6ae2682cb9eca2`  
CI workflow commit: `3b258746b2ef9c367dfc4f46376393e76334c9d7`

- All 86 project snapshot paths from the local source manifest are present in the GitHub tree.
- The GitHub tree contains 87 files total: 86 project files plus `.github/workflows/tests.yml`.
- Ten representative files (README, pyproject, upstream lock/config, MMG adapter, COLAV model adapter, CORALL risk module, heading graph, LangGraph workflow, tests, and this report) were fetched back from GitHub and compared byte-for-byte at the text level; all matched.
- Repository metadata confirms private visibility and push/admin permission for the connected account.
- GitHub Actions workflow configuration was committed. No workflow run was visible in the Actions runs API at acceptance time; therefore remote CI is configured but not yet reported as passed.

The local 55-test result is separate from upstream runtime verification. The repository upload does not mean third-party source repositories have been copied into this project. Upstream projects remain separate, license-aware checkouts managed by the scripts and upstream register.


## MMG stage 1 additions (2026-11-26)

Added after the baseline validation above:

- `ShipMMGAdapter.from_pymaneuvering_adapter()` for same-vessel parameter mapping into ShipMMG dataclasses. The mapping records model-form limitations (C1/C2 wake, environmental loads and equation/integrator differences).
- `experiments/mmg_metrics.py` for straight-line, turning-circle, zig-zag and paired trajectory metrics.
- `scripts/run_mmg_comparison.py` for paired calm-water tests with the same rudder/propeller schedule, plus independent threshold-triggered zig-zag runs for each backend.
- New repository tests: parameter mapping, maneuvering metrics and benchmark schedule logic.
- GitHub Actions smoke-test step for the benchmark runner CLI.

These new repository tests have **not yet been run as part of the full repository test suite** in this session. Isolated scratch tests of the corresponding mapping, metric and scheduling logic passed (2 + 6 + 2 cases), but those are not a substitute for running `pytest` against the checked-out repository.

The current environment cannot resolve GitHub/PyPI DNS, so the real ShipMMG and pymaneuvering packages have not been installed or executed. No straight-line, turning-circle, zig-zag simulation curves or backend RMSE results are claimed yet. Execute the protocol in `docs/mmg_stage1_protocol.md` on the Python 3.11 server before marking either upstream backend runtime-verified.

Latest repository main commit at the time of this update: `1d57d246f1c17ef0bcd0be09458a7bcefae1f226`.
