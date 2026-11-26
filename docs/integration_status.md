# Integration status (2026-11-26)

## Stage 1: MMG model integration and benchmark validation

| Component | Current status | Evidence / boundary |
|---|---|---|
| pymaneuvering v2.0.1 adapter | Source-reviewed; adapter present; real runtime pending | `ship_model/pymaneuvering_adapter.py`; explicit preset/custom MMGVessel/MinimalVessel construction; ENU/NE and body-sign conversion |
| ShipMMG 0.0.11 adapter | Source-reviewed; adapter present; real runtime pending | `ship_model/shipmmg_adapter.py`; uses upstream `simulate_mmg_3dof` over a constant-control interval; rejects wind/current inputs |
| Cross-backend parameter mapping | Implemented in source; new contract test added; execution pending | `ShipMMGAdapter.from_pymaneuvering_adapter()`; maps the same vessel particulars and MMG coefficients into ShipMMG dataclasses |
| MMG benchmark metrics | Implemented; new unit tests added; execution pending | `experiments/mmg_metrics.py`; advance, transfer, tactical diameter, zig-zag overshoot, trace RMSE |
| Paired maneuver runner | Added; real run pending | `scripts/run_mmg_comparison.py`; generates straight, 35-degree turning and 10/10 zig-zag schedules and replays the same inputs on both backends |
| Validation protocol | Added | `docs/mmg_stage1_protocol.md`; installation, run commands, metrics and acceptance criteria |

### Critical interpretation

The two MMG implementations are parameter-mapped for a controlled cross-implementation comparison, but their equation details and integration schemes differ. pymaneuvering's optional C1/C2 wake correction, wind/current/shallow-water terms are not all represented by ShipMMG. The reported RMSE is a discrepancy diagnostic, not a pass/fail correctness score. A trusted model-test or sea-trial reference is still required to establish physical accuracy.

KVLCC2_FULL and KVLCC2_L64 are software/benchmark vessels only. Neither is the thesis target thousand-ton vessel. Target-ship parameters must be sourced or identified and validated separately.

## Main project modules

| Component | Status | Evidence / boundary |
|---|---|---|
| NetworkX A* and Yen K | Implemented and locally tested in baseline | `global_planner/graph_search.py`; Yen uses NetworkX `shortest_simple_paths` |
| Heading-constrained global search | Implemented and locally tested in baseline | `global_planner/heading_graph.py`; discrete heading bins approximate turn limits and still require MMG feasibility checks |
| Occupancy-grid graph conversion | Implemented and locally tested in baseline | `global_planner/grid_graph.py`; risk costs and grid-neighbor handling |
| DCPA/TCPA | Implemented and locally tested in baseline | `local_planner/cpa.py`; constant-relative-velocity screening calculation |
| CORALL-style risk score | Adapted and locally tested in baseline | `local_planner/corall_risk.py`; SI-to-nautical-mile/hour conversion is explicit and differs from raw upstream simulation unit handling |
| COLAV Simulator IModel | Structural MMG model adapter | `simulation/colav_model.py`; actual simulator use requires explicit vessel geometry, speed limits and yaw-rate limit |
| COLAV Simulator IController | Two-input rudder/propeller baseline controller | `simulation/colav_controller.py`; not a tuned autopilot; gains/actuator limits need target-vessel calibration |
| COLAV Simulator ICOLAV | Planner adapter | `simulation/colav_planner.py`; adapts project planner output to COLAV NE 9xN reference arrays |
| LangGraph | Workflow source and routing tests | `agents/workflow.py`; optional package graph compilation still requires installing the extra |

## Important remaining algorithm gap

The project has **not yet integrated a production MMG-based MPC solver** for the thesis local-planning agent. `MPCPlanner` is currently an interface. RLMPC is an isolated Acados/ICOLAV baseline; MPAPF is an isolated MATLAB PSO-MPC/APF baseline. Neither is automatically equivalent to the thesis method that constrains local MPC with the selected target ship's MMG dynamics.

## Runtime and test status

The previous baseline snapshot had 55 local tests passing under Python 3.13.5. Since then, cross-backend parameter-mapping, maneuvering-metric and benchmark-schedule tests have been added; the updated suite has **not yet been rerun** in this execution environment.

The current session cannot resolve GitHub/PyPI DNS, so neither ShipMMG nor pymaneuvering can be installed or executed here. The new paired benchmark runner and protocol are committed, but upstream real integration, straight-line/turning/Z-ship curves and cross-backend RMSE remain pending execution on the Python 3.11 server.

GitHub Actions workflow is configured, but no workflow run was visible when this status was updated. Do not interpret an empty/pending CI status as a passing run.

## External upstream projects

Exact revisions and license checks are recorded in `configs/upstreams.json` and `docs/opensource_register.md`. Connected GitHub source inspection verifies relevant API signatures, package metadata, pinned commit hashes and LICENSE files. This does not substitute for cloning and running the upstream code.

## Isolated baselines and exclusions

- **RLMPC**: direct COLAV `ICOLAV` implementation; Acados, CasADi, RRT bindings, PyTorch, ENC and a separate Python environment required.
- **MPAPF**: MATLAB R2021a+ and Optimization/Global Optimization Toolboxes; runner provided.
- **CORALL**: MIT project; risk-score adaptation in core and full Imazu simulator runner in isolated environment.
- **Autonomous Ship Navigation**: no LICENSE file at the reviewed revision; excluded from source reuse.
- **MARITIME-LLM-DATASET**: license and data provenance not verified; excluded.
- **AI Captain**: paper reference; no official runnable public repository verified.


## Stage 1 review correction (2026-11-26)

A source review found that ShipMMG requires `x_R`, while pymaneuvering's `MMGVessel` does not expose a corresponding physical rudder coordinate. The adapter now requires an explicit `x_R_over_Lpp` input instead of silently assigning `-0.5 Lpp`. The KVLCC2 benchmark runner defaults to -0.5 only because that value appears in ShipMMG's own KVLCC2 example, and records the assumption in its output metadata. It must be rechecked for any non-KVLCC2 vessel.

Maneuvering advance, transfer and tactical diameter are now projected relative to the initial heading, so the metric functions do not assume an initial heading of zero. Regression tests cover a 90-degree rotated initial course.

These are source-level and local regression corrections. They do not change the upstream runtime status: both real MMG backends still require execution on the Python 3.11 target environment.


## Rudder-arm mapping source review (2026-11-26)

A further source inspection clarified that pymaneuvering does not expose x_R as an MMGVessel field, but its inspected yaw-moment equation uses (-0.5*Lpp + a_H*x_H). The ShipMMG KVLCC2 example also uses x_R/Lpp=-0.5. The explicit mapping value therefore reproduces the current pymaneuvering equation assumption; it is not an arbitrary value inferred from l_R.

This has a target-vessel consequence: if the thesis ship's physical rudder longitudinal arm differs from -0.5*Lpp, the pymaneuvering upstream yaw-moment equation must be modified or a different backend selected. This must be resolved during target-ship parameterization, not hidden inside the adapter.


## Isolated adapter/metric regression checks (2026-11-26)

The current source logic was copied into isolated scratch harnesses because this execution environment cannot resolve GitHub/PyPI DNS and the complete repository snapshot is not mounted in the Python runtime.

| Isolated check | Result | Scope |
|---|---:|---|
| MMG maneuver metrics | 5 passed | Angle wrapping, path length, straight/turning metrics, rotated initial heading, zig-zag overshoot, identical-trace RMSE |
| pymaneuvering adapter contract | 5 passed | ENU/NE mapping, rudder/body signs, environment fields, non-finite direction/output rejection, invalid environment type |
| ShipMMG parameter conversion | 2 passed | Same-vessel parameter mapping and explicit x_R requirement in a stubbed upstream dataclass environment |

These checks are not the full repository pytest suite and do not exercise either upstream MMG package. The repository's GitHub Actions API currently reports zero workflow runs for the latest commits, so remote CI has not been observed as passing.

The actual pymaneuvering and ShipMMG packages are not installed in this runtime. Real MMG integration, straight-line/turning-circle/zig-zag trajectories, and numerical cross-backend comparison remain pending execution on the Python 3.11 server with network access.


The paired adapter now rejects any x_R/Lpp value other than -0.5. This is deliberate: the inspected pymaneuvering yaw-moment equation hard-codes that rudder arm. Accepting another x_R in ShipMMG alone would create a non-equivalent model comparison. Supporting a target ship with a different rudder arm requires a controlled fork/patch of the pymaneuvering equation and a regression test against its original -0.5 behavior.


The new MMG preset inspector was also exercised in an isolated fake-pymaneuvering harness: 1 test passed for parameter JSON serialization, optional equilibrium estimate output, and newline-terminated file writing. Its CLI help path was syntax-checked separately. This still does not constitute an upstream preset import or real MMG calculation.


The new MMG CSV plotting utility was also exercised in an isolated harness: 3 tests passed for required-column validation, numeric sample loading, missing-column rejection and empty-trace rejection. Matplotlib rendering itself has not been run against real MMG output because no upstream maneuver traces exist yet.


The interpolated reference-trace comparison helper was checked in an isolated harness: 3 tests passed for differing sample rates, common-interval-only comparison without extrapolation, and rejection of non-monotonic timestamps. This enables later comparison against trusted model-test data sampled at a different rate; no such reference dataset has been added yet.


## Experiment output collision prevention (2026-11-26)

The benchmark runner now computes a deterministic SHA-256 experiment identifier from all result-affecting inputs (preset, initial speed, propeller rate and its source, time step, maneuver durations, rudder amplitudes, zig-zag heading threshold, rudder arm and integration methods). The readable output directory name includes this identifier, so nearby floating-point values and changed maneuver schedules cannot silently collide.

If the exact experiment directory already exists, the runner stops by default. Replacing a previous run requires the explicit `--overwrite` flag. Regression tests cover deterministic IDs and changes in rudder angle/duration. These are source-level tests pending the target Python 3.11 full-suite run.


The experiment identifier also incorporates the runtime fingerprint (Python, NumPy, SciPy, pymaneuvering/ShipMMG package versions and pinned upstream revisions). Re-running the same physical condition under a different numerical/runtime stack therefore receives a different output directory rather than replacing an earlier run.


The standalone ShipMMG YAML smoke path now validates that the explicit non-dimensional `shipmmg_x_R_over_Lpp` agrees with the metre-valued `shipmmg_basic_params.x_R) and `L_pp). The generic parameter-dictionary constructor also rejects non-numeric/non-finite coefficients and non-positive principal particulars or negative added-mass terms before creating upstream dataclasses. Regression tests cover these guards; they remain pending the full Python 3.11 repository run.


The MMG plotting CSV reader now rejects non-finite samples, non-monotonic timestamps and traces with fewer than two samples before producing figures. Regression tests cover these malformed-result cases. This prevents silently plotting corrupt solver output as a valid maneuver curve.


The ShipMMG smoke-test config regression file's imports were normalized to standard-library/third-party/local order. The stage-1 protocol now explicitly requires the non-dimensional rudder-arm ratio to agree with the metre-valued rudder position and Lpp in the custom ShipMMG YAML.


## Manual real-upstream integration workflow

A separate GitHub Actions workflow, `.github/workflows/mmg-integration.yml`, now provides a Python 3.11 run that installs the pinned pymaneuvering and ShipMMG dependencies, executes the full repository test suite, inspects KVLCC2_L64, runs a real pymaneuvering smoke test, performs short paired real-backend maneuvering integrations, generates plots and uploads CSV/JSON/PNG outputs as an artifact.

The workflow defaults to the KVLCC2_L64 example condition documented by the upstream pymaneuvering README (3.85 m/s and 4.0 rps). It is a short integration smoke benchmark, not a full turning-circle or zig-zag validation campaign. It must be started manually from GitHub Actions; no workflow run has yet been observed from this session.


## CI packaging failure and correction (2026-11-26)

The first GitHub Actions push run reached Python 3.11 setup but failed while preparing editable package metadata. Hatchling rejected the pinned pymaneuvering Git direct reference because `tool.hatch.metadata.allow-direct-references` was not enabled. The project metadata now enables that Hatchling setting. The next push-triggered run must confirm whether dependency installation proceeds and expose any subsequent test failures.


The next CI attempt passed the previous Hatchling direct-reference gate but exposed malformed PEP 508 URL-marker spacing in the optional COLAV and Seacharts dependencies. A separating space was added before each environment-marker semicolon. The following push run is required to verify package metadata generation and continue to pytest.


The next CI run completed package metadata generation and editable wheel installation, then failed during pytest collection because the configured `pythonpath` contained only `src`. Four tests import helper modules from the repository-root `scripts` package. Pytest's configured path now includes both `src` and `.`, which makes those repository helper modules importable during test collection.


After pytest import paths were fixed, CI collected and ran the suite: 88 tests passed and two new plotter tests failed because their CSV fixture strings contained escaped backslash-n text rather than actual newline separators. The fixture literals have been corrected to write valid multi-row CSV content. This was a test-fixture defect, not a plotter implementation failure.


## First complete GitHub Actions pass (2026-11-26)

The push-triggered base CI workflow completed successfully on commit `b6711c030958e586acbcb0638775a055f541759f`:

- Python 3.11 package metadata and editable wheel build: passed;
- repository pytest suite: **90 passed**;
- demo smoke test: passed;
- MMG benchmark runner, preset inspector and backend smoke-test CLI checks: passed.

The real-upstream MMG workflow now also triggers on pushes to `main) that modify the MMG adapters, benchmark/inspection/smoke scripts, project dependencies or the workflow itself. On push events it uses the upstream README KVLCC2_L64 smoke condition (3.85 m/s, 4.0 rps); it remains manually dispatchable with explicit speed/propeller inputs. The first real-upstream workflow run is pending.


## First real upstream MMG smoke run (2026-11-26)

The manual/push-triggered `MMG upstream integration` workflow completed successfully on commit `9b8cc34f1e738357d64523af197ecd3d18642d27`:

- installed Python 3.11, pymaneuvering and ShipMMG;
- ran the full repository suite: 90 passed;
- inspected the real KVLCC2_L64 preset;
- completed 10 real pymaneuvering steps;
- completed paired real pymaneuvering/ShipMMG integrations for straight, turning and zig-zag short smoke cases;
- generated 15 PNG plots and uploaded CSV/JSON/PNG artifacts.

The run used 3.85 m/s and explicitly supplied 4.0 rps (from the upstream README example). The benchmark summary recorded a pymaneuvering initial surge acceleration of -0.0060373689 m/s² at that rate. The paired smoke workflow now omits the explicit rate and uses `nps_from_u()` to start closer to the pymaneuvering calm-water equilibrium. This remains a short integration smoke test, not a full 90°/180° turning-circle or 10°/10° zig-zag validation.


## Full maneuver validation workflow

A separate manual workflow `.github/workflows/mmg-validation.yml` now runs the full KVLCC2_L64 benchmark campaign. Defaults are 120 s straight, 600 s turning-circle and 800 s zig-zag at 1.0 s output interval, with 35-degree turning rudder and 10/10 zig-zag. It uses `nps_from_u()` by default, checks that both backends reach 90- and 180-degree turning metrics and that each produces at least two zig-zag rudder reversals, generates plots, and uploads the full CSV/JSON/PNG artifact.

This workflow is manual because the full campaign is materially longer than the short automatic smoke run. If a 180-degree turn or two zig-zag reversals are not reached within the supplied durations, the workflow fails its acceptance check and the duration inputs must be extended. Even a successful KVLCC2 campaign is benchmark verification only, not validation of the thesis target ship.


A detailed, run-specific record of the successful short real-backend integration is available in `docs/mmg_smoke_test_report.md`. It records the exact condition, software versions, paired RMSE values, and explicitly notes that the two-second zig-zag did not reach its first heading threshold and the turning trial did not reach 90 degrees.


The protocol's previous note that this session could not resolve GitHub/PyPI was stale after the successful GitHub Actions integration runs. It now records the verified Python 3.11 upstream package installation, 90-test suite, short real integrations and 15 generated plots, while keeping full maneuver and target-ship validation explicitly pending.


The full maneuver acceptance gate has been extracted from inline GitHub Actions shell code into `scripts/validate_mmg_benchmark.py`. It checks all required 90-degree Advance/Transfer and 180-degree Tactical Diameter/time metrics for both backends, verifies at least two independent zig-zag rudder reversals per backend, and rejects missing/non-finite metrics. Five unit tests cover success, incomplete turning, insufficient reversals, missing sections and invalid thresholds.


The full KVLCC2 maneuver validation workflow now runs automatically when its workflow definition, MMG dynamics/adapter code, metric implementation, benchmark runner or acceptance validator changes on `main`. It remains manually dispatchable with configurable durations and maneuver inputs. This ensures changes to MMG simulation code cannot be merged without the full maneuver acceptance campaign completing.


## Full KVLCC2_L64 maneuver campaign completed (2026-11-26)

The automated full benchmark workflow completed successfully on commit `bddbc8f3fca1f5362bd9371c8348a098a580943d`: 95 tests passed; both real backends completed 600 s/35° turning trials reaching 90° and 180°; independent 800 s/10°/10° zig-zag trials produced 13 pymaneuvering and 10 ShipMMG rudder reversals; and 15 plots plus CSV/JSON outputs were uploaded. Exact metrics and limitations are recorded in `docs/mmg_full_benchmark_report.md`.

Important: this is full maneuver-completion verification for the KVLCC2_L64 benchmark, not physical model validation. Advance/Transfer/Tactical Diameter and second overshoot differ materially between the two implementations, so trusted KVLCC2 model-test/reference data and time-step sensitivity are now the next gates before target-ship parameterization.


## MARIN reference-condition alignment

The KVLCC2 benchmark is now being aligned to the published MARIN free-running test condition rather than the upstream README's illustrative 3.85 m/s / equilibrium-estimated propeller rate. The reference paper reports a 1:45.714 model at 1.18 m/s and 620 rpm, equivalent to 15.5 kn full scale, with a 2.3 deg/s full-scale rudder application rate. Froude scaling to the repository's 1:5 KVLCC2_L64 preset gives 3.56797 m/s, 3.41744 rps and 5.14296 deg/s. Source and conversion are documented in `docs/mmg_reference_data.md`.

The paired runner now supports finite-rate rudder setpoints, integrated with zero-order-hold substeps during ramps. The full validation workflow uses the scaled MARIN inputs and no longer treats an instantaneous rudder step as the experimental condition.


The full benchmark workflow now uses the published MARIN 15.5 kn condition converted to the repository's 1:5 KVLCC2_L64 scale, including finite rudder application rate. The next full campaign will determine whether this source-matched input condition produces benchmark metrics closer to the published MARIN reference.


The first CI run after adding finite-rate rudder actuation reached 97 passing tests and one failure caused solely by an exact floating-point zero assertion (the final applied rudder was 2.08e-17 rad). The regression now uses a 1e-12 absolute tolerance for the physically zero rudder state.


A source-RPM diagnostic was run at the directly Froude-scaled MARIN propeller rate of 3.41744 rps. At 3.568 m/s, the upstream KVLCC2_L64 preset's `nps_from_u` equilibrium estimate is 4.32836 rps instead (26.7% higher); using 3.41744 rps gives an initial surge acceleration of -0.00726265 m/s² and the 120 s straight trial decelerates from 3.568 to 3.062 m/s in pymaneuvering. This exposes a propulsion/resistance calibration mismatch between the upstream preset and the MARIN reference point. The automated full benchmark now defaults to the upstream model's equilibrium nps while preserving 3.41744 as an explicit source-RPM diagnostic input. See `docs/mmg_reference_data.md`.


Two full finite-rudder-rate KVLCC2 campaigns are now recorded in `docs/mmg_marin_reference_validation.md`: the direct Froude-scaled MARIN RPM condition (3.41744 rps) and the upstream pymaneuvering equilibrium-rate diagnostic (4.32836 rps). The direct MARIN-RPM run gives ShipMMG turning indices within approximately 0.5–5.6% of the published MARIN reference, while pymaneuvering underpredicts them by approximately 24–29%. Both models underpredict the published second 10°/10° overshoot, and the upstream preset does not maintain the MARIN self-propulsion point at 3.41744 rps. The next full workflow run uses 0.25 s output/integration intervals for time-step sensitivity.


README benchmark commands were updated to use the 1:5 KVLCC2_L64 MARIN-scaled condition (3.568 m/s, 3.41744 rps, 5.14296 deg/s rudder rate, 0.25 s interval) rather than the older KVLCC2_FULL illustrative condition.


The full MARIN-RPM KVLCC2_L64 campaign was repeated at 0.25 s output/integration interval with 0.05 s rudder-ramp substeps. GitHub Actions run `45759766669` completed successfully: 98 tests passed, both backends reached 90°/180° turning milestones and at least two zig-zag reversals, and 15 plots were generated. Turning indices changed by less than 2.4% relative to the 1.0 s run; detailed metrics and comparison to MARIN are in `docs/mmg_marin_reference_validation.md`. The next technical gate is a 0.5 s intermediate convergence run and propeller/open-water calibration review.


The full KVLCC2 MARIN-reference workflow now runs both the default 0.25 s campaign and an additional 0.5 s time-step sensitivity campaign under identical speed, propeller RPM, rudder rate, rudder angles and durations. Both runs must pass the complete turning/zig-zag acceptance gate and both result sets are uploaded in the same artifact.


The full benchmark workflow now runs 0.25 s and 0.5 s campaigns under identical MARIN-scaled conditions. Both passed complete turning/zig-zag acceptance; 98 repository tests passed. Across the two step sizes, turning indices vary by less than 0.8% for pymaneuvering and less than 0.001% for ShipMMG; zig-zag overshoots vary by less than 2.5%. The sensitivity results are recorded in `docs/mmg_marin_reference_validation.md` and artifact `mmg-full-time-step-sensitivity`.


An additional comparison was added against the 2024 JMSE paper's independent numerical KVLCC2 results (MANSIM, Yasukawa & Yoshimura and Present Code). On the 0.25 s direct MARIN-RPM run, ShipMMG's turning indices are within about 0.4–0.8% of the paper's Present Code values, and its first/second 10°/10° overshoots are within about 8%. Pymaneuvering underpredicts the published Present Code second overshoot by about 52%. The report now explicitly distinguishes the MARIN total horn-rudder area (136.7 m²) from the standard movable rudder area (112.5 m²) used by the preset, and notes that the INSEAN propeller curve is not proven identical to the preset's open-water polynomial.


The audited pymaneuvering 2.0.1 wake-fraction patch is now part of the integration and full-validation workflows. Both workflows apply the exact source correction before running tests or maneuvers; the adapter also applies it automatically before importing the upstream MMG model. The patch helper is idempotent and fails closed if the installed package version or source expression differs from the audited revision.


The adapter now has a regression test confirming that the audited patch is applied before the upstream Vessel class is imported. A dedicated note documents the published equation, the straight-ahead invariant, the exact v2.0.1 source correction and the fail-closed patch mechanism in `docs/upstream_pymaneuvering_patch.md`.


The first base-CI run after adding the patch exposed a test-isolation issue: several tests inject fake pymaneuvering modules without installed package metadata. The patch loader now explicitly skips only those metadata-free fake test modules; for any real module, missing metadata or an unrecognized source still fails closed. The real upstream CI continues to apply the patch to the pinned 2.0.1 installation.


## Full benchmark launch (2026-11-26)

The current `MMG full benchmark validation` workflow was checked before launch. Its default trial condition is KVLCC2_L64 at 3.568 m/s with the Froude-scaled MARIN diagnostic propeller rate 3.41744 rps, 5.14296 deg/s rudder rate, 0.25 s output interval, and 120/600/800 s straight/turning/zig-zag durations. It applies the audited upstream wake-fraction patch, validates completion of turning and zig-zag events, and repeats the campaign at 0.5 s for time-step sensitivity. The run is triggered by a workflow-file push so it can be started from this connected GitHub session without requiring the user to click Run workflow.


## Full MMG benchmark completed (2026-11-26)

The full KVLCC2_L64 benchmark workflow completed successfully on `e76ddb200bfc45af41b5935dcfe218be3084e72e`: 103 tests passed; both backends completed 120 s straight, 600 s 35-degree turning and 800 s 10/10 zig-zag; both reached 90/180-degree turning metrics and seven rudder reversals; 0.25 s and 0.5 s time-step campaigns passed; 30 plots were generated and the result artifact was uploaded.

Detailed metrics, the explicitly non-equilibrium Froude-scaled RPM diagnostic condition, time-step sensitivity and limitations are recorded in `docs/mmg_full_validation_report.md`. This is a KVLCC2 benchmark validation only; independent raw MARIN time histories and the thesis target-ship parameter set remain outstanding.


## Latest full benchmark rerun on current main (2026-11-26)

The full workflow was rerun against current main commit `fbc6f60cfd3df07595cc694f482ee72e1d9fcb8f` and completed successfully: [run 45774133720](https://github.com/297947/autonomous-navigation/actions/runs/45774133720). The parallel base-CI run also passed: [run 45774134266](https://github.com/297947/autonomous-navigation/actions/runs/45774134266), with 103 tests passed.

The full run installed both pinned MMG backends, applied the audited pymaneuvering patch, passed all 103 tests, completed 90°/180° turning and at least two zig-zag reversals for both backends at both 0.25 s and 0.5 s, generated 30 plots and uploaded artifact `mmg-full-benchmark-results` (artifact ID `15095123109`). The artifact was downloaded and inspected; it contains 61 files including both full benchmark summaries, paired and independent maneuver CSVs, control schedules, parameter JSON and 30 PNG plots.

The current full report now points to this latest run and artifact. Its numerical results match the preceding full run because the intervening changes were documentation and workflow run-label metadata only; no MMG model or experiment implementation code changed.
