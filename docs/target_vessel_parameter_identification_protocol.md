# Thesis target-vessel MMG parameter identification protocol

**Status: intake and preflight implemented; target-vessel parameter identification has not started.**

## 1. Current evidence audit

The project handover identifies the research object only as a parameterized, typical thousand-ton-class ship. The repository does not currently contain an exact target-vessel identity, approved loading condition, principal-particulars source, propulsion/rudder drawings, target-vessel MMG derivative set, or target-vessel maneuvering trial data. The checked-in configs/ship_parameters.example.yaml is deliberately null-valued. It is a data-entry template, not a parameter set.

Accordingly:
- KVLCC2_L64 and KVLCC2_FULL remain software/reference benchmarks only.
- No target-vessel parameter values are inferred from the nominal tonnage.
- No KVLCC2 coefficient is copied into the target-vessel configuration.
- No target-vessel MMG run or physical-validation claim is authorized by the current repository evidence.

## 2. Required evidence package

| Group | Required data | Preferred evidence |
|---|---|---|
| Vessel identity and condition | exact vessel/type, loading condition, scale basis, water density | approved vessel particulars and loading-condition record |
| Principal particulars | Lpp, B, draft, displacement mass/volume, Cb | general arrangement, hydrostatic table, stability booklet |
| Mass properties | longitudinal CG, yaw inertia, added masses/inertia | inclining/stability data, loading calculation, captive-test identification |
| Propeller | diameter, position, open-water Kt/Kq coefficients, wake fraction, thrust deduction, operating rpm | propeller drawing, open-water test, propulsion trial |
| Rudder | movable area, span/chord, x_R, aspect ratio, lift gradient, interaction and flow-straightening factors | rudder arrangement and profile drawings, rudder test |
| Hull/MMG derivatives | X/Y/N derivatives and resistance terms | PMM/CMT captive tests, validated identification dataset, or explicitly labelled empirical prior |
| Actuators | rudder angle/rate limits, steering gear response, propeller rpm/rate limits | steering-gear and propulsion specifications, measured response |
| Validation references | straight run, turning circle, zig-zag, loading/speed/propeller/rudder conditions | model test or sea-trial time histories and maneuvering indices |

Every parameter must have a source ID, exact page/table/figure/equation/dataset locator, derivation or identification method, units, sign convention and uncertainty statement. If a source does not report uncertainty, record not_reported; do not invent an uncertainty value.

## 3. Parameter evidence classes

1. **Measured / manufacturer specification** — directly reported in a drawing, technical specification, model test or sea trial.
2. **Derived** — computed from sourced inputs. Record the equation, input source IDs and propagated uncertainty.
3. **Identified** — estimated from a named dataset using a documented objective function, constraints, fitting domain and parameter bounds. Preserve the raw dataset and fitting code.
4. **Empirical estimate** — an initial prior only. The upstream pymaneuvering MinimalVessel calibrator can provide an initial MMGVessel estimate, but this is not target-vessel identification and is not physical validation.

Do not mix parameter values from different loading conditions or scales without an explicit conversion and provenance record.

## 4. Recommended identification sequence

### Stage A — freeze the vessel and operating condition

- Assign an exact vessel ID and configuration revision.
- Freeze the loading condition and displacement.
- Decide whether the model is full scale or model scale; record the length scale ratio.
- Record water density and the source of the value.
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

## 5. Backend compatibility constraints

### ShipMMG

The direct ShipMMGAdapter.from_parameter_dicts() path accepts a complete ShipMMG basic-parameter and maneuvering-parameter set. Its custom parameter path can represent a sourced physical x_R value, subject to the upstream ShipMMG equations and parameter conventions. The adapter currently does not pass wind/current forcing.

### pymaneuvering

PymaneuveringAdapter.from_custom_mmg_vessel() accepts a complete upstream MMGVessel mapping. from_minimal_vessel() invokes an empirical calibrator and must be treated as an initial estimate only.

The inspected pymaneuvering yaw-moment equation hard-codes the rudder moment arm at -0.5 Lpp and its MMGVessel does not expose a matching x_R field. The paired pymaneuvering-to-ShipMMG adapter therefore currently accepts only x_R/Lpp=-0.5. If the target vessel has another rudder arm:
- do not force its value to -0.5;
- either use a backend that represents the sourced geometry, or modify and regression-validate the upstream pymaneuvering yaw-moment equation;
- do not describe a mismatched cross-backend run as a same-parameter comparison.

The effective-flow parameter l_R is not a substitute for x_R.

### KVLCC2 reference mismatch remains separate

The existing KVLCC2 MARIN comparison records unresolved differences between the Froude-scaled MARIN propeller operating point and the upstream preset's self-equilibrium RPM, as well as rudder-area definition and propeller open-water provenance. These are KVLCC2 benchmark issues; they do not supply target-vessel parameters.

## 6. Automated preflight and acceptance states

Run:

python scripts/validate_target_vessel_parameters.py --config configs/ship_parameters.yaml --json-out results/target_vessel_parameter_preflight.json

The validator checks:
- all required ShipMMG fields are present and finite;
- positive/non-negative dimensional quantities have valid signs;
- target identity, loading condition, scale and coordinate-convention basis are declared;
- x_R is consistent with x_R/Lpp;
- every parameter has traceable source provenance and an uncertainty statement;
- identified coefficients name their dataset and identification method;
- a non--0.5 x_R/Lpp is flagged as incompatible with the current paired pymaneuvering adapter.

Readiness states are intentionally separate:
- **blocked** — required values, metadata or provenance are missing;
- **parameterized_not_physically_validated** — a complete sourced parameter set is available for a backend smoke test, but physical validation is not complete;
- **physically_validated** — the model has source-backed straight, turning-circle and zig-zag validation trials and contains no parameters still labelled empirical estimates.

Passing this preflight is not a substitute for running the real backend or comparing it with independent trial data.

## 7. Immediate next input required

The next research action depends on obtaining the target vessel's exact identity and at least one primary data package: approved principal particulars/general arrangement, loading-condition data, propulsion/rudder drawings, and any model-test or sea-trial maneuvering records. Until those are available, keep the target configuration null and continue only with software, benchmark and parameter-intake work.
