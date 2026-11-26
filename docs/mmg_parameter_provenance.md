# MMG parameter provenance and validation

## Benchmark models are not the thesis target ship

The pymaneuvering repository documents:
- KVLCC2_L64: a 64 m, 1:5 scale model of a 320 m KVLCC2;
- KVLCC2_FULL: a 320 m full-scale benchmark model.

Both are useful for software smoke tests and maneuvering benchmark comparisons. Neither should be treated as the parameter set of the thesis's parameterized typical thousand-ton ship. ShipMMG example parameters have the same benchmark-only status.

## Required target-ship provenance

Record:
- principal particulars: Lpp, breadth, draft, displacement, block coefficient, propeller/rudder particulars;
- mass properties: mass, CG, yaw moment of inertia;
- MMG hydrodynamic derivatives and identification source;
- loading condition and water density;
- parameter units and sign conventions;
- source document, model test, sea trial, or identification procedure;
- validation maneuvers and error metrics.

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

Run straight-line, turning-circle, and zig-zag maneuvers. Compare advance, transfer, tactical diameter, overshoot angles, speed loss, and time histories with trusted reference data. Record the calibration source, test condition, solver, step size, and parameter revision. Do not tune the model solely to make a planner's output look smooth.
