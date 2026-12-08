# Target-vessel MMG parameter identification protocol

**Status: parameter intake and dataset-quality tooling implemented; target-vessel identification has not started.**

## 1. Current evidence audit

The project handover identifies the research object only as a parameterized, typical thousand-ton-class ship. The repository does not currently contain an exact target-vessel identity, approved loading condition, primary particulars, propulsion/rudder drawings, target-vessel MMG derivative set, or target-vessel maneuvering trial data. The checked-in target parameter template is deliberately null-valued.

Accordingly:
- KVLCC2_L64 and KVLCC2_FULL remain software/reference benchmarks only.
- No target-vessel parameter values are inferred from nominal tonnage.
- No KVLCC2 coefficient is copied into the target-vessel configuration.
- No target-vessel MMG run or physical-validation claim is authorized by the current evidence.

## 2. Required evidence package

| Group | Required data | Preferred evidence |
|---|---|---|
| Vessel identity and condition | exact vessel/type, loading condition, scale basis, water density | approved vessel particulars and loading-condition record |
| Principal particulars | Lpp, B, draft, displacement mass/volume, Cb | general arrangement, hydrostatic table, stability booklet |
| Mass properties | longitudinal CG, yaw inertia, added masses/inertia | inclining/stability data, loading calculation, captive-test identification |
| Propeller | diameter, position, open-water Kt/Kq coefficients, wake fraction, thrust deduction, operating rpm | propeller drawing, open-water test, propulsion trial |
| Rudder | movable area, span/chord, x_R, aspect ratio, lift gradient, interaction and flow-straightening factors | rudder arrangement/profile drawings and rudder test |
| Hull/MMG derivatives | X/Y/N derivatives and resistance terms | PMM/CMT captive tests, validated identification dataset, or explicitly labelled empirical prior |
| Actuators | rudder angle/rate limits, steering-gear response, propeller rpm/rate limits | steering-gear and propulsion specifications, measured response |
| Validation references | straight run, turning circle, zig-zag, loading/speed/propeller/rudder conditions | model test or sea-trial time histories and maneuvering indices |

Every parameter must have a source ID, exact page/table/figure/equation/dataset locator, derivation or identification method, units, sign convention and uncertainty statement. If a source does not report uncertainty, record not_reported; do not invent an uncertainty value.

## 3. Parameter evidence classes

1. **Measured / manufacturer specification** — directly reported in a drawing, technical specification, model test or sea trial.
2. **Derived** — computed from sourced inputs. Record the equation, input source IDs and propagated uncertainty.
3. **Identified** — estimated from a named dataset using a documented objective function, constraints, fitting domain and parameter bounds. Preserve raw data and fitting code.
4. **Empirical estimate** — an initial prior only. The upstream pymaneuvering MinimalVessel calibrator can provide an initial MMGVessel estimate, but this is not target-vessel identification and is not physical validation.

Do not mix parameter values from different loading conditions or scales without an explicit conversion and provenance record.

## 4. Standard maneuvering-trial data format

Each raw model-test/sea-trial file must remain immutable. Convert a working copy into the canonical SI CSV format documented in docs/mmg_trial_data_schema.md. One CSV and one JSON manifest represent one vessel, one loading condition, one maneuver and one test condition.

The canonical CSV columns are:
- time_s
- x_east_m, y_north_m
- heading_enu_rad
- surge_mps, sway_mps
- yaw_rate_radps
- rudder_angle_rad
- propeller_rps

The manifest records vessel identity, loading condition, scale, original source reference, SHA-256 of the normalized CSV, channel units, measurement/derivation method, source locator and uncertainty. Do not fill unavailable state channels with zero. If a channel is derived or estimated, record the processing method and uncertainty.

Run the dataset-quality validator before any identification:

python scripts/validate_mmg_trial_data.py --csv data/target_vessel/trials/turning_circle.csv --manifest data/target_vessel/trials/turning_circle.manifest.json --json-out results/turning_circle_dataset_check.json

A result of valid_dataset means only that the file passed structural, numeric, hash, channel-provenance and maneuver-input checks. It does not mean the MMG model is identified or physically validated.

## 5. Recommended identification sequence

### Stage A — freeze vessel and operating condition

- Assign an exact vessel ID and configuration revision.
- Freeze loading condition and displacement.
- Decide full-scale or model-scale; record length scale ratio.
- Record water density and its source.
- Resolve body-axis, rudder-angle and yaw-rate sign conventions.

### Stage B — establish geometry and mass properties

- Populate Lpp, B, draft, displacement, Cb and propeller/rudder geometry.
- Obtain x_G and I_zG from the same loading condition.
- Keep displacement volume [m^3] distinct from displacement mass [kg].
- Keep physical rudder arm x_R [m] distinct from effective-flow parameter l_R [-].
- Keep physical propeller position and each backend's dimensional/non-dimensional convention explicit.

### Stage C — identify propulsion and hydrodynamic coefficients

- Reconcile resistance and self-propulsion before using an RPM as an equilibrium operating point.
- Identify or source open-water propeller coefficients and wake/thrust-deduction terms.
- Obtain MMG X/Y/N derivatives from captive tests or a documented system-identification procedure.
- If empirical formulas are used, preserve them as priors and perform sensitivity/uncertainty analysis.
- Do not tune coefficients solely to reduce route-tracking error.

### Stage D — calibrate and independently validate

Use separate calibration and validation datasets. At minimum, retain:
- straight-line speed / propeller equilibrium and speed-loss traces;
- turning-circle advance, transfer and tactical diameter;
- zig-zag first and second overshoot angles and reversal times.

Compare full time histories as well as summary indices. Record loading condition, initial speed, propeller rate, rudder schedule/rate, water density, depth, solver, time step and parameter revision. Conduct time-step and parameter-sensitivity checks. Validation data must not also be used as the only calibration data.

## 6. Backend compatibility constraints

### ShipMMG

The direct ShipMMGAdapter.from_parameter_dicts() path accepts a complete ShipMMG basic-parameter and maneuvering-parameter set. Its custom parameter path can represent a sourced physical x_R value, subject to the upstream ShipMMG equations and parameter conventions. The adapter currently does not pass wind/current forcing.

### pymaneuvering

PymaneuveringAdapter.from_custom_mmg_vessel() accepts a complete upstream MMGVessel mapping. from_minimal_vessel() invokes an empirical calibrator and must be treated as an initial estimate only.

The inspected pymaneuvering yaw-moment equation hard-codes the rudder moment arm at -0.5 Lpp and its MMGVessel does not expose a matching x_R field. The paired pymaneuvering-to-ShipMMG adapter therefore currently accepts only x_R/Lpp=-0.5. If the target vessel has another rudder arm:
- do not force its value to -0.5;
- use a backend that represents the sourced geometry, or modify and regression-validate the upstream pymaneuvering yaw-moment equation;
- do not describe a mismatched cross-backend run as a same-parameter comparison.

The effective-flow parameter l_R is not a substitute for x_R.

### KVLCC2 reference mismatch remains separate

The existing KVLCC2 MARIN comparison records unresolved differences between the Froude-scaled MARIN propeller operating point and the upstream preset's self-equilibrium RPM, as well as rudder-area definition and propeller open-water provenance. These are KVLCC2 benchmark issues; they do not supply target-vessel parameters.

## 7. Automated preflight and acceptance states

Parameter preflight:

python scripts/validate_target_vessel_parameters.py --config configs/ship_parameters.yaml --json-out results/target_vessel_parameter_preflight.json

Dataset preflight:

python scripts/validate_mmg_trial_data.py --csv PATH --manifest PATH --json-out REPORT.json

The parameter preflight checks required ShipMMG fields, dimensional sanity, source registry, per-parameter provenance, scale/loading metadata, coordinate-convention basis and x_R consistency. The dataset validator checks the actual normalized CSV bytes and SHA-256, canonical SI columns, finite values, strictly increasing time, channel provenance and basic maneuver-input excitation.

Readiness states:
- **blocked** — required values, metadata or provenance are missing/invalid.
- **parameterized_not_physically_validated** — a complete sourced parameter set is available for backend smoke tests, but physical validation is not complete.
- **validation_evidence_declared_review_required** — the configuration declares the three maneuver types; the parameter preflight has not inspected raw trial files or model errors. Independent technical review remains mandatory.

Neither validator may output a physically validated status. Passing them is not a substitute for real backend simulation, calibration/identification, comparison with independent trial data and scientific review.

## 8. Immediate next input required

The next research action depends on obtaining the target vessel's exact identity and primary data package: approved principal particulars/general arrangement, loading-condition data, propulsion/rudder drawings, and model-test or sea-trial maneuvering records. Until those are available, keep the target configuration null and continue only with software, benchmark and data-intake work.


## 9. Public reference-vessel separation

Nawigator XXI N7 is a separate literature-reproduction reference only. Its parameter audit is in docs/nawigator_xxi_n7_reference_audit.md and data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml. It must not be copied into the thesis target-vessel parameter file. The N7 Lpp and P/D source conflicts and incomplete wake correction must be resolved before reproduction.

The Rhine inland bulk carrier study provides an inland/shallow-water reference but uses an extended Abkowitz four-quadrant model and has a different displacement. The JICA 650 DWT sea-cum-river vessel provides dimensions only. None of these references establishes the target ship's propulsion arrangement or its MMG coefficients.
