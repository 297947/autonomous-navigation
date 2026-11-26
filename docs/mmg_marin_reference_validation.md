# MARIN KVLCC2 reference-condition validation

## 1. Reference source and condition

The benchmark source is Quadvlieg & Brouwer (2011), *KVLCC2 Benchmark Data Including Uncertainty Analysis to Support Manoeuvring Predictions*. The KVLCC2 free-running model was tested at a 1:45.714 scale, 15.5 kn full-scale-equivalent approach speed, 620 rpm model-scale propeller rate and 2.3 deg/s full-scale rudder application rate.

A 2024 JMSE paper reproduces the MARIN FR turning and zig-zag comparison values (Table 3 and Table 4):
- +35° turning: Advance/Lpp = 3.25, Transfer/Lpp = 1.36, Tactical Diameter/Lpp = 3.34;
- +10°/10° zig-zag: first overshoot 8.2°, second overshoot 21.9°.

Sources:
- Quadvlieg & Brouwer (2011): https://upcommons.upc.edu/server/api/core/bitstreams/379e80ab-7bfc-4404-8f4c-7b1bbbac6d12/content
- Choi & Lee (2024), JMSE 12(10), 1831: https://doi.org/10.3390/jmse12101831

## 2. Froude-scaled KVLCC2_L64 condition

The repository's KVLCC2_L64 preset is the 1:5 model (Lpp=64 m). Froude conversion from the MARIN 1:45.714 model gives:

| Input | KVLCC2_L64 |
|---|---:|
| Initial speed | 3.568 m/s |
| Propeller rate from 620 rpm model test | 3.41744 rps |
| Rudder rate from 2.3 deg/s full scale | 5.14296 deg/s |
| Rudder ramp integration substep | 0.05 s |
| Output/integration interval | 0.25 s |

The direct MARIN-scaled RPM is not an equilibrium point for the current upstream KVLCC2_L64 parameter set: pymaneuvering reports an initial surge acceleration of -0.00726265 m/s² at 3.568 m/s. Its own calm-water equilibrium estimate is 4.32836163 rps (26.7% higher). This is a model/propeller calibration discrepancy, not a reason to silently replace the experimental RPM. Both operating points are retained as separate test conditions.

## 3. First finite-rudder-rate full campaign: direct MARIN RPM

- Workflow: [MMG full benchmark validation #45758900835](https://github.com/297947/autonomous-navigation/actions/runs/45758900835)
- Commit: `678612d3a4369b61fba85c44fdffc43c330c0a3b`
- Python: 3.11
- Test suite: 98 passed
- Real backends: pymaneuvering 2.0.1, ShipMMG 0.0.11
- Full trial: 120 s straight, 600 s / 35° turning, 800 s / 10°/10° zig-zag
- Rudder-rate model: 5.14296 deg/s, 0.1 s ramp substeps
- Acceptance: both backends reached 90°/180° turning metrics and at least two independent zig-zag reversals

### Turning-circle results

MARIN reference values are scaled by Lpp=64 m.

| Metric | MARIN reference | pymaneuvering | ShipMMG |
|---|---:|---:|---:|
| Advance at 90° | 208.00 m | 157.14 m | 206.45 m |
| Transfer at 90° | 87.04 m | 61.80 m | 87.45 m |
| Tactical Diameter at 180° | 213.76 m | 154.81 m | 201.84 m |
| Relative Advance error | — | -24.45% | -0.74% |
| Relative Transfer error | — | -29.00% | +0.47% |
| Relative Tactical Diameter error | — | -27.58% | -5.58% |

ShipMMG's turning-circle indices are close to the MARIN values for this input condition. Pymaneuvering underpredicts the three indices materially. This is an observed result for the mapped upstream parameter set, not proof that ShipMMG is universally more accurate.

### Zig-zag overshoots

| Metric | MARIN +10°/10° | pymaneuvering | ShipMMG |
|---|---:|---:|---:|
| First overshoot | 8.2° | 6.81° | 5.25° |
| Second overshoot | 21.9° | 7.32° | 13.65° |

Both implementations underpredict the MARIN second overshoot, especially pymaneuvering. The overshoot definition is the additional heading beyond the ±10° check angle after rudder reversal.

### Initial-speed equilibrium check

At the direct MARIN-scaled 3.41744 rps, the 120 s straight trial ended at:
- pymaneuvering: 3.062 m/s (from 3.568 m/s);
- ShipMMG: 3.241 m/s (from 3.568 m/s).

This confirms the upstream preset does not reproduce the MARIN self-propulsion point at the Froude-scaled 620 rpm. It is a key calibration issue and limits interpretation of the maneuvering-index comparison.

## 4. Alternative equilibrium-rate diagnostic

- Workflow: [MMG full benchmark validation #45759404259](https://github.com/297947/autonomous-navigation/actions/runs/45759404259)
- Propeller rate: 4.32836 rps, from `pymaneuvering.nps_from_u(3.568)`
- Rudder rate: 5.14296 deg/s
- Output interval: 1.0 s
- Test suite: 98 passed
- Full maneuver acceptance: passed

| Metric | MARIN reference | pymaneuvering | ShipMMG |
|---|---:|---:|---:|
| Advance at 90° | 208.00 m | 147.43 m | 187.75 m |
| Transfer at 90° | 87.04 m | 57.10 m | 80.03 m |
| Tactical Diameter at 180° | 213.76 m | 145.86 m | 189.26 m |
| First 10°/10° overshoot | 8.2° | 6.95° | 4.97° |
| Second 10°/10° overshoot | 21.9° | 7.21° | 12.74° |

This condition keeps pymaneuvering close to its own straight-line equilibrium, but ShipMMG accelerates from 3.568 to 3.793 m/s over the 120 s straight run. The two backends therefore do not share a common equilibrium RPM. This is a separate model-equilibrium diagnostic, not the primary MARIN-RPM comparison.

## 5. Conclusions and next validation gates

1. The finite-rate rudder actuator is now represented in both backends with the same commanded setpoint and substep policy.
2. Under the direct MARIN-scaled RPM, ShipMMG closely reproduces the MARIN +35° turning indices, while pymaneuvering does not.
3. Both backends underpredict the MARIN second 10°/10° overshoot; this requires further investigation.
4. The upstream KVLCC2_L64 propeller model does not reproduce the MARIN 620 rpm self-propulsion point at the same Froude-scaled speed. This mismatch must be resolved before claiming a complete physical validation.
5. A time-step sensitivity study at 1.0, 0.5 and 0.25 s is still required. The next full validation workflow defaults to 0.25 s.
6. The results apply only to the KVLCC2_L64 benchmark. They do not validate the thesis target ship.


## 6. Refined integration interval: 0.25 s

- Workflow: [MMG full benchmark validation #45759766669](https://github.com/297947/autonomous-navigation/actions/runs/45759766669)
- Commit: `b93f707040e2b00e7dc8df43daaa1ba87a13cb5c`
- Condition: direct MARIN-scaled RPM 3.41744 rps, speed 3.568 m/s, rudder rate 5.14296 deg/s
- Output/integration interval: 0.25 s
- Rudder ramp substep: 0.05 s
- Test suite: 98 passed
- Full turning and zig-zag completion gates: passed
- Plot output: 15 PNG files

| Metric | pymaneuvering (0.25 s) | ShipMMG (0.25 s) |
|---|---:|---:|
| Advance at 90° | 157.02 m | 206.54 m |
| Transfer at 90° | 63.23 m | 87.45 m |
| Tactical Diameter at 180° | 156.18 m | 201.84 m |
| First 10°/10° overshoot | 6.26° | 5.25° |
| Second 10°/10° overshoot | 7.15° | 13.65° |
| Rudder reversals | 9 | 7 |

### 1.0 s versus 0.25 s comparison

| Metric | Backend | Change from 1.0 s to 0.25 s |
|---|---|---:|
| Advance | pymaneuvering | -0.08% |
| Transfer | pymaneuvering | +2.32% |
| Tactical Diameter | pymaneuvering | +0.88% |
| Advance | ShipMMG | +0.04% |
| Transfer | ShipMMG | -0.002% |
| Tactical Diameter | ShipMMG | -0.001% |

The main turning-circle indices are reasonably stable between 1.0 s and 0.25 s for this condition, especially in ShipMMG. Pymaneuvering's Transfer changes by 2.32%, so a 0.5 s intermediate run would further characterize convergence. The 0.25 s result is now the default full-workflow condition.

The 10°/10° overshoot values are also broadly stable under the refinement for ShipMMG. Pymaneuvering's first overshoot changes from 6.81° to 6.26°; its second changes from 7.32° to 7.15°.

## 7. Current engineering interpretation

The direct MARIN RPM condition is the primary reference comparison. Under this condition, ShipMMG's 35° turning indices are close to the published MARIN values, while pymaneuvering's are materially lower. Both backends underpredict the published second 10°/10° overshoot, and the upstream preset's propeller model does not maintain the experimental approach speed at the Froude-scaled MARIN RPM.

The equilibrium-rate diagnostic at 4.32836 rps is retained separately because it answers a different question: how each upstream implementation behaves when the propeller rate is chosen to balance pymaneuvering's own calm-water surge equation. It is not a substitute for the experimental 620 rpm input.

The next engineering task is therefore not more interface work. It is to reconcile the KVLCC2 propeller/open-water and resistance calibration, check the source of the hydrodynamic derivatives and wake corrections, and run a 0.5 s intermediate time-step sensitivity case before treating either backend as the validated reference model.


## 8. Intermediate 0.5 s time-step sensitivity

The full workflow also ran a 0.5 s campaign with identical MARIN-scaled speed, propeller RPM, rudder rate, maneuver amplitudes and durations.

- Workflow: [MMG full benchmark validation with 0.25 s + 0.5 s campaigns](https://github.com/297947/autonomous-navigation/actions/runs/45760152519)
- Commit: `a42ea47fde7c14f70b247592f9b4b4e04c5e2218`
- Test suite: 98 passed
- Both 0.25 s and 0.5 s campaigns passed the turning/zig-zag completion validator.
- Both result directories, CSVs, JSON summaries and plots are included in artifact `mmg-full-time-step-sensitivity`.

### Metric comparison: 0.5 s versus 0.25 s

| Metric | Backend | 0.5 s | 0.25 s | Relative change |
|---|---|---:|---:|---:|
| Advance at 90° | pymaneuvering | 157.09 m | 157.02 m | -0.05% |
| Transfer at 90° | pymaneuvering | 62.75 m | 63.23 m | +0.77% |
| Tactical Diameter | pymaneuvering | 155.72 m | 156.18 m | +0.29% |
| Advance at 90° | ShipMMG | 206.54 m | 206.54 m | +0.0005% |
| Transfer at 90° | ShipMMG | 87.45 m | 87.45 m | -0.0002% |
| Tactical Diameter | ShipMMG | 201.84 m | 201.84 m | +0.0001% |
| First overshoot | pymaneuvering | 6.263° | 6.255° | -0.12% |
| Second overshoot | pymaneuvering | 7.331° | 7.149° | -2.49% |
| First overshoot | ShipMMG | 5.249° | 5.249° | +0.006% |
| Second overshoot | ShipMMG | 13.649° | 13.649° | <0.001% |

The principal turning indices are numerically stable between 0.5 s and 0.25 s for this benchmark condition. Pymaneuvering's second zig-zag overshoot changes by about 2.5%; ShipMMG's overshoots are effectively unchanged. The repository therefore retains 0.25 s as the default full-validation interval and 0.5 s as the automated sensitivity check.

This is numerical time-step sensitivity, not physical validation. The differences to MARIN remain, especially the second zig-zag overshoot and the propulsion equilibrium mismatch.


## 9. Comparison with the published numerical KVLCC2 results

The 2024 JMSE comparison table reports not only MARIN FR experimental values but also MANSIM, Yasukawa & Yoshimura, and the authors' Present Code results. The current KVLCC2_L64 preset uses the standard movable-rudder area (4.5 m² at 1:5 scale, corresponding to 112.5 m² full scale), which matches the 2024 paper's Table 1 definition of movable rudder area. This makes the published numerical columns useful independent implementation references, although their exact propeller-rate and actuator assumptions still need to be matched before a strict reproduction claim.

### Turning-circle indices, normalized by Lpp

| Metric | Yasukawa & Yoshimura | Present Code | pymaneuvering (0.25 s) | ShipMMG (0.25 s) |
|---|---:|---:|---:|---:|
| Advance/Lpp | 3.62 | 3.24 | 2.453 | 3.227 |
| Transfer/Lpp | 1.58 | 1.37 | 0.988 | 1.366 |
| Tactical Diameter/Lpp | 3.71 | 3.18 | 2.440 | 3.154 |

ShipMMG is within approximately 0.4%, 0.3% and 0.8% of the published Present Code indices for Advance, Transfer and Tactical Diameter respectively. Pymaneuvering is materially lower. These are numerical cross-implementation comparisons, not experimental measurements.

### +10°/10° zig-zag overshoots

| Metric | Yasukawa & Yoshimura | Present Code | pymaneuvering (0.25 s) | ShipMMG (0.25 s) |
|---|---:|---:|---:|---:|
| First overshoot | 5.8° | 5.7° | 6.26° | 5.25° |
| Second overshoot | 20.5° | 14.9° | 7.15° | 13.65° |

ShipMMG is close to the published Present Code overshoots (about 8% lower for both). Pymaneuvering's second overshoot is about 52% lower than Present Code and requires further investigation.

## 10. Rudder geometry and propeller provenance caveats

Two details prevent treating the MARIN FR column as an exact same-geometry comparison without further reconciliation:

1. Quadvlieg & Brouwer (2011) describe the MARIN test rudder as a horn-type rudder with a **total lateral area** of approximately 136.7 m². The 2024 JMSE Table 1 and the current upstream KVLCC2_L64 preset refer to the **movable part** of the rudder, 112.5 m² full-scale equivalent (4.5 m² at 1:5 scale). These are not automatically interchangeable area definitions. Do not replace the preset's A_R with 136.7/25 without reconciling the horn and movable-area geometry.
2. Quadvlieg & Brouwer state that the MARIN model propeller was loaned from INSEAN. The current upstream preset uses the published MMG open-water polynomial coefficients k0/k1/k2. The available sources do not establish that these are the same propeller open-water curve. The 620 rpm MARIN self-propulsion point and the upstream preset's nps_from_u equilibrium therefore remain different operating points.

The direct MARIN-RPM run is retained as a source-condition diagnostic. The 2024 Present Code/Yasukawa columns are retained as independent numerical references for the standard KVLCC2 parameterization. Neither comparison removes the need to verify the precise rudder/propeller configuration and model-test input conditions.
