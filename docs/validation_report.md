# Local validation report

Date: 2026-11-25  
Project version: 0.4.0  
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
