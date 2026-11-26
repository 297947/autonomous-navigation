# Upstream installation and verification guide

The main project targets Python 3.11. Keep the main dependency set lean and install optional components only when validating them. The external repositories are cloned at the exact commits in `configs/upstreams.json`.

## 1. Fetch approved upstream repositories

```bash
python scripts/fetch_upstreams.py --dry-run
python scripts/fetch_upstreams.py
```

The fetch script refuses license-gated projects and writes actual checked-out commit hashes to `docs/upstream-lock.json`. It never overwrites an existing checkout unless `--update` is supplied.

## 2. ShipMMG 0.0.11

```bash
uv sync --extra dev --extra shipmmg
python -c "from shipmmg.mmg_3dof import simulate_mmg_3dof; print('ShipMMG import OK')"
cd repos/shipmmg && pytest
```

The project adapter expects upstream `Mmg3DofBasicParams` and `Mmg3DofManeuveringParams`. It uses `simulate_mmg_3dof` over a two-point time interval for each constant-control step. ShipMMG's public EOM uses a planar x/y/psi convention; the project adapter interprets this as ENU by default. Fill `configs/ship_parameters.yaml` from the example template, then run `python scripts/smoke_test_shipmmg.py --config configs/ship_parameters.yaml --propeller-rps <value>`. Confirm straight-line and turning-circle sign conventions against the upstream example before using it in research experiments.

## 3. pymaneuvering v2.0.1

```bash
uv sync --extra dev --extra pymaneuvering
python -c "from pymaneuvering import Vessel, VTYPE; v=Vessel(new_from=VTYPE.KVLCC2_FULL); print(type(v).__name__)"
python scripts/smoke_test_pymaneuvering.py --preset KVLCC2_FULL --steps 10
```

Do not silently default to KVLCC2_L64: upstream documents it as a 64 m 1:5 scale model of a 320 m vessel. KVLCC2_FULL is the 320 m benchmark. Neither is the thesis target ship. Use `PymaneuveringAdapter.from_custom_mmg_vessel()` for a complete parameter set, or `from_minimal_vessel()` for an initial empirical estimate. The latter is not a substitute for parameter identification and maneuvering-trial validation.

Run at least straight-line, turning-circle, and zig-zag tests, and compare against reference data before promoting a parameter set to the thesis configuration.

For a paired same-parameter comparison against ShipMMG, install both optional extras and run:

```bash
uv sync --extra dev --extra pymaneuvering --extra shipmmg
python scripts/run_mmg_comparison.py --preset KVLCC2_FULL --speed-mps <reference_speed_mps> --dt-s 1.0
```

The script maps the selected pymaneuvering vessel parameters into ShipMMG and replays the same rudder/propeller schedule on both implementations. It writes straight-line, 35-degree turning-circle and 10/10 zig-zag CSV traces plus RMSE/ maneuver metrics under `results/mmg_validation/`. The two implementations have different equation details and integrators, so the reported RMSE is a discrepancy diagnostic, not a correctness score. See `docs/mmg_stage1_protocol.md` for the complete protocol and acceptance criteria.


## 4. COLAV Simulator 1.0.0

Use Python 3.11. Its upstream project requires `>=3.10,<3.12`; the project extra pins both COLAV Simulator and the exact `seacharts` Git revision declared by the upstream `pyproject.toml`.

```bash
uv sync --extra dev --extra colav
python -c "from colav_simulator.core.models import IModel; from colav_simulator.core.controllers import IController; from colav_simulator.core.colav.colav_interface import ICOLAV; print('COLAV interfaces OK')"
```

Before full simulator tests, obtain/configure a valid ENC chart dataset. The bridge includes a two-input rudder/propeller controller because COLAV's generic pass-through controller normally emits three generalized-force inputs.

## 5. CORALL

Keep its dependency environment isolated because its LLM and visualization dependencies may conflict with the main LangGraph stack.

```bash
cd repos/CORALL
python -m venv .venv
# Activate the environment, then:
pip install -r requirements.txt
```

Run without LLM first:

```bash
python scripts/run_corall_benchmark.py --python repos/CORALL/.venv/bin/python --case 1 --sim-time 450 --dt 0.1
```

The project-level risk-score function is a unit-normalized adaptation; it is not an exact reproduction of the upstream simulation loop's unit handling.

## 6. RLMPC

Keep RLMPC separate. It needs Acados, CasADi, COLAV Simulator, RRT Rust bindings, PyTorch and other dependencies.

```bash
cd repos/rlmpc
./install_project.sh
python run_examples/run_antigrounding_nmpc_near_land_tracking.py
```

The project runner is `python scripts/run_rlmpc_demo.py --python /path/to/rlmpc/.venv/bin/python`. Its upstream class requires an ENC and vessel metadata in the COLAV call context.

## 7. MPAPF MATLAB baseline

MATLAB R2021a+ and Optimization Toolbox / Global Optimization Toolbox are required.

```bash
python scripts/run_mpapf_matlab.py --matlab matlab --script case1_1.m
```

## 8. License-gated projects

`automanous-ship-navigation` has no LICENSE file at the pinned revision; `MARITIME-LLM-DATASET` license/provenance is unverified. They are excluded from `fetch_upstreams.py` and from copied project source until permission is established.
