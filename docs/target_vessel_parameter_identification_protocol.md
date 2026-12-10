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


## 9. Public reference-vessel roles after the M1102 reproduction

The public-data audit now supports a three-reference strategy. These vessels/models must remain separate parameter configurations; their hydrodynamic derivatives must not be mixed.

| Reference | Role | Why it is useful | Limitation |
|---|---|---|---|
| Nawigator XXI | Primary size/full-scale manoeuvring reference | Displacement volume 1,126 m³; about 1,154 t at the explicit 1,025 kg/m³ assumption; Lpp about 54–57 m; full-scale sea-trial-derived hull derivatives and manoeuvring indices | Research/training vessel, not cargo; Lpp and several MMG equation/propulsion items remain unresolved; deep-water trials only |
| Nelton M1102 | Independent cargo-ship MMG solver benchmark | Public CP401 KT/KQ curve, complete Table 35 CFD-based parameter set and close independent reproduction of Table 36 turning/zig-zag indices | About 21,812 t derived full-scale displacement at 1,025 kg/m³; 1:25 model-scale reference; not a 1,000 t size match |
| 2024 inland pusher-barge model | Confined/shallow-water method benchmark | Free-running tests at multiple depth ratios and published confined-water manoeuvring modelling | Pusher-barge train, about 2,141 m³ displacement volume; propulsion/steering differs from a single-screw cargo vessel |

### 9.1 Target-vessel implication

Nawigator XXI is currently the closest publicly documented reference by displacement and principal dimensions, while M1102 is the stronger independently reproduced cargo-ship MMG benchmark. The pusher-barge study should be used only to validate shallow-water modelling methods, not as a source of target-vessel hull or propeller coefficients.

No exact public dataset has yet been verified for a single-screw ordinary general-cargo/multipurpose vessel of approximately 1,000 t displacement that includes all MMG inputs and downloadable free-running time histories.

### 9.2 Data acquisition priority

Do not request the M1102 published parameter set; it is publicly available and its Table 36 benchmark has a close independent reproduction. Do not request the pusher-barge published tables before extracting the public paper.

The next highest-value external clarification is a narrow Nawigator XXI author query covering:
1. the Lpp actually used with the published derivatives (54.13 m or 56.85 m);
2. the sign convention for Table 4 R0=-0.0138;
3. the missing negative-βP wake-law C2 parameter;
4. the xP coordinate basis and CPP pitch/shaft operating point used in the manoeuvring trial;
5. whether raw Navdec/NMEA or processed CSV time histories can be shared.

Until those clarifications are received, keep the N7 ledger non-executable. The target-vessel configuration remains null-valued until a real target hull/loading condition and its own propulsion/rudder particulars are identified.


## 10. Working geometry and identification pipeline (2026-12-09)

To avoid waiting for a specific vessel identity before progressing the software and design studies, a provisional 1,000 t displacement geometry envelope is now available at:
- `data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml`
- `docs/target_cargo_1000t_design_basis.md`

The working geometry is Lpp=48.41 m, B=9.0 m, draft=3.0 m, derived Cb=0.7464. The 48.41 m Lpp uses an explicitly assumed 0.94 ratio applied to the JICA/VIWA 650 DWT reported length of 51.50 m. The 1,000 t displacement mass is the project requirement; 1,025 kg/m³ is a provisional density assumption. The VIWA 1,000 DWT dimensions are retained as a negative-control shape, not mistaken for 1,000 t displacement.

Propulsion remains unresolved. Three architectures are kept as independent hypotheses in `data/reference_vessels/target_cargo_1000t_design_basis/propulsion_architecture_matrix.yaml`. A generic component-wrench aggregator is implemented, but it does not yet provide propeller open-water, rudder inflow or interaction physics for multi-actuator layouts.

The target hull-derivative identification core is implemented in `src/shipnav/ship_model/mmg_hull_identification.py`, with a CSV interface in `scripts/identify_mmg_hull_derivatives.py`. It supports separate v-prime and beta bases and reports regression rank, condition number, residual RMSE, coefficient standard errors and excitation coverage. Synthetic recovery tests pass for both bases.

The identification input is not raw GPS/IMU data: it requires hull-force samples after propeller/rudder force separation and MMG nondimensionalization. The target's actual coefficients remain unidentified until such force-separated data or sufficient trial/appendage information exists. The existing null-valued target template remains unchanged.

Immediate next work is to implement an auditable empirical-prior estimator from Yoshimura et al. (2025) and/or the public S1-S20 dataset, then compare independent prior branches against the selected design geometry without averaging N7 and M1102 coefficients.


## 11. DWT feasibility and operational reference points (2026-12-10)

The design-envelope builder now evaluates whether a source vessel's reported DWT is strictly below the target displacement mass. A vessel with DWT equal to or greater than the 1,000 t target cannot itself be the target vessel, because displacement includes positive lightship mass in addition to deadweight.

This corrects the interpretation of MINH TUAN 02: JICA Table 19.1.7 reports 1,002 DWT, 53.75 × 8.59 m, draft 3.80 m, speed 9.2 kn and power 408 CV. A public identity record links the former name MINH TUAN 02 to TRUNG NGHIA 02 (IMO 8954178), a general cargo ship built in 1998. It is retained as a named cargo-vessel geometry/operating reference, not as a 1,000 t displacement hull.

JICA Table 19.1.6 reports a Ninh Binh Port sea-river 1,000 DWT vessel at 73.7 × 10.8 m, draft 3.0 m, speed 16.7 km/h (9.02 kn), with two 225 CV engines. This confirms two engines only; shaft and propeller counts remain unknown.

Additional Table 19.1.7 points include QUOC VIET 09 (993 DWT, 8.8 kn, 428 CV) and QUANG VINH 07 (1,046 DWT, 10.0 kn, 408 CV). The selected data define a comparison envelope of approximately 8.8–10.0 kn and 300–331 kW installed power. Do not transfer this envelope as a target requirement; use it to set conditional propulsion sensitivity cases.

The working target geometry remains the VIWA 650 DWT sea-river shape anchor because its DWT is below the 1,000 t displacement target, making the loading-mass interpretation physically possible. The target remains a design scenario, not an identified ship.
