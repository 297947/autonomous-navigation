# MMG parameter provenance and validation

## Benchmark models are not the thesis target ship

The pymaneuvering repository documents:
- KVLCC2_L64: a 64 m, 1:5 scale model of a 320 m KVLCC2;
- KVLCC2_FULL: a 320 m full-scale benchmark model.

Both are useful for software smoke tests and maneuvering benchmark comparisons. Neither should be treated as the parameter set of the thesis's parameterized typical thousand-ton ship. ShipMMG example parameters have the same benchmark-only status.

The repository currently has no exact target-vessel identity, principal-particulars document, loading-condition record, propulsion/rudder drawing, target-vessel hydrodynamic derivative set or target-vessel maneuvering trial dataset. configs/ship_parameters.example.yaml is a null-valued intake template. No target-vessel MMG simulation or physical-validation claim is supported yet.

## Required target-ship provenance

Record:
- exact vessel identity, loading condition, model scale and water density;
- principal particulars: Lpp, breadth, draft, displacement, block coefficient, propeller/rudder particulars;
- mass properties: mass, CG, yaw moment of inertia;
- MMG hydrodynamic derivatives and identification source;
- parameter units and sign conventions;
- source document, model test, sea trial, or identification procedure;
- uncertainty or an explicit not_reported statement for every parameter;
- validation maneuvers and error metrics.

Use docs/target_vessel_parameter_identification_protocol.md as the intake and calibration protocol.

## Automated parameter and trial-data preflight

Parameter preflight:

python scripts/validate_target_vessel_parameters.py --config configs/ship_parameters.yaml --json-out results/target_vessel_parameter_preflight.json

Trial dataset preflight:

python scripts/validate_mmg_trial_data.py --csv PATH --manifest PATH --json-out REPORT.json

The parameter checker verifies the required ShipMMG parameter groups, dimensional sanity, source registry, per-parameter provenance, scale/loading metadata, coordinate-convention basis and x_R consistency.

The trial-data checker validates the exact normalized CSV bytes against a SHA-256 manifest, canonical SI channels, finite numeric values, strictly increasing timestamps, channel provenance and basic rudder excitation for turning-circle/zig-zag inputs. The standard format is documented in docs/mmg_trial_data_schema.md.

These checks establish data and parameter readiness only. Neither tool identifies coefficients, runs MMG, compares model predictions with trial data or certifies physical validity. Even when all three trial types are declared, the parameter preflight returns validation_evidence_declared_review_required and requires independent technical review; it never outputs physically_validated.

## pymaneuvering construction modes

1. PymaneuveringAdapter.from_preset("KVLCC2_FULL") or KVLCC2_L64 for explicit benchmark use.
2. from_custom_mmg_vessel() for a complete upstream MMGVessel parameter mapping.
3. from_minimal_vessel() for the upstream empirical calibrator. This produces an initial estimate only; supply f_alpha explicitly because the upstream calibrator otherwise prompts interactively.

## ShipMMG-only rudder position parameter

ShipMMG's Mmg3DofBasicParams requires the physical rudder longitudinal coordinate x_R in metres. The inspected pymaneuvering MMGVessel does not expose a matching x_R parameter field. However, its inspected yaw-moment equation contains the term (-0.5*Lpp + a_H*x_H), which is equivalent to hard-coding x_R/Lpp=-0.5. Its l_R parameter is an effective-flow correction coefficient and is not interchangeable with x_R.

Therefore:
- provide x_R_over_Lpp explicitly when mapping pymaneuvering parameters into ShipMMG;
- the paired mapping currently enforces x_R/Lpp=-0.5 so that the two backends use the same rudder moment arm;
- if the target ship has a different rudder longitudinal arm, pymaneuvering's upstream yaw-moment equation must be modified before a valid paired comparison, or a different MMG backend selected;
- verify the value against the selected ship's rudder arrangement and record x_R = x_R_over_Lpp * Lpp with each experiment.

## Validation before thesis use

Use separate calibration and validation datasets. Run straight-line, turning-circle, and zig-zag maneuvers. Compare advance, transfer, tactical diameter, overshoot angles, speed loss, and full time histories with trusted reference data. Record the calibration source, test condition, solver, step size, parameter revision and uncertainty. Do not tune the model solely to make a planner's output look smooth.

A dataset passing the structural validator is not a model-validation result. Physical validation requires actual backend runs, independent experimental data, documented error metrics and scientific review.


## Public literature reference: Nawigator XXI N7

A source ledger is stored at data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml and reviewed in docs/nawigator_xxi_n7_reference_audit.md. It is deliberately marked non-executable. Do not use it as a target-vessel parameter file.

Key unresolved items:
- N7 paper Lpp 56.85 m conflicts with official and 2016 values of 54.13 m.
- N7 paper P/D 0.924 conflicts with 2016/ITTC value 0.942.
- Table 4 does not clearly provide C2 for negative propeller inflow angle.
- xP is derived from a separate propeller arrangement source and depends on the selected Lpp basis.
- water density, CPP pitch condition and raw manoeuvring time histories remain incomplete.

Nawigator XXI is a research vessel (official DWT about 300 t; ITTC displacement about 1,150 t), not the thesis cargo target. The Rhine inland bulk carrier is a separate shallow-water reference using an extended Abkowitz model, not standard MMG. The JICA 650 DWT VIWA sea-cum-river entry supplies dimensions only, not displacement or MMG coefficients.
