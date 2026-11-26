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
