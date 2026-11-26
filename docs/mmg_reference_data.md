# KVLCC2 benchmark reference condition and scale conversion

## Primary experimental source

Quadvlieg, F.H.H.A. and Brouwer, J. (2011), *KVLCC2 Benchmark Data Including Uncertainty Analysis to Support Manoeuvring Predictions*, MARINE 2011.

Open PDF: https://upcommons.upc.edu/server/api/core/bitstreams/379e80ab-7bfc-4404-8f4c-7b1bbbac6d12/content

The paper reports:
- KVLCC2 model scale ratio: 1:45.714;
- model draft: 20.80 m full-scale equivalent;
- free-running approach speed: 15.5 kn full-scale;
- model propeller rate: 620 rpm at 1.18 m/s during the self-propulsion speed run;
- full-scale-equivalent rudder application rate: 2.3 deg/s;
- turning-circle tests at ±35° and zig-zag tests at ±10°/10° and ±20°/20°.

The paper describes the MARIN free-running tests and the uncertainty analysis of advance, tactical diameter and zig-zag overshoot angles. The measured model-scale traces are scaled to full scale using Froude similarity.

A second open-access source reproduces the KVLCC2 benchmark comparison tables:

Choi, W.-J. and Lee, J.-S. (2024), “A Balanced Path-Following Approach to Course Change and Original Course Convergence for Autonomous Vessels”, *Journal of Marine Science and Engineering*, 12(10), 1831. https://doi.org/10.3390/jmse12101831

Its Table 3 reports the MARIN free-running reference indices for +35° as:
- Advance/Lpp = 3.25
- Transfer/Lpp = 1.36
- Tactical Diameter/Lpp = 3.34

Its Table 4 reports MARIN free-running zig-zag overshoots:
- +10°/10°: first 8.2°, second 21.9°
- -10°/10°: first 9.5°, second 15.0°

The same table also reports MANSIM and Yasukawa & Yoshimura comparison values. These are separate numerical/model sources, not experimental ground truth.

## Froude conversion to the repository's KVLCC2_L64 preset

The repository preset is the 1:5 scale KVLCC2 model (Lpp = 64 m), while the MARIN free-running model is 1:45.714 scale. The ratio between the two model lengths is:

`lambda_ratio = 45.714 / 5 = 9.1428`

For Froude similarity:
- velocity scales with the square root of length ratio;
- time scales with the square root of length ratio;
- propeller revolutions per second scale inversely with the square root of length ratio;
- rudder angular rate scales with the square root of length ratio.

Using the reported MARIN model condition (1.18 m/s, 620 rpm) and 2.3 deg/s full-scale rudder rate:

| Input | Conversion | KVLCC2_L64 value |
|---|---|---:|
| Initial speed | 1.18 × sqrt(45.714/5) | 3.56797 m/s |
| Propeller rate | (620/60) / sqrt(45.714/5) | 3.41744 rps (MARIN RPM-equivalent) |
| Rudder rate | 2.3 × sqrt(5) | 5.14296 deg/s |

The full-scale approach speed implied by the source model condition is 7.978 m/s, approximately 15.51 kn, consistent with the paper's 15.5 kn test condition.

The direct Froude-scaled MARIN propulsion point is 3.41744 rps. However, at 3.568 m/s the current upstream KVLCC2_L64 preset's own calm-water equilibrium solver returns 4.32836 rps, a 26.7% difference. At the directly scaled 3.41744 rps, the preset has an initial surge-acceleration residual of -0.00726265 m/s² and loses speed during the straight-run diagnostic (3.568 to 3.062 m/s over 120 s in the current run). This indicates that the preset's propeller/resistance calibration does not reproduce the MARIN self-propulsion point. It would be misleading to silently treat the scaled MARIN RPM as equilibrium for this upstream parameter set.

Therefore, the automated full maneuver campaign defaults to 4.32836 rps, the calm-water equilibrium estimate for the selected upstream preset at 3.568 m/s, so the approach speed is maintained by the model before maneuvering. The workflow still accepts an explicit propeller rate; pass 3.41744 rps to run the direct Froude-scaled MARIN RPM diagnostic and retain the non-zero initial acceleration residual in the report. Both conditions are useful, but they answer different questions. The finite rudder rate remains 5.14296 deg/s, applied using 0.1 s zero-order-hold substeps during each rudder ramp. The ideal instantaneous-actuator mode remains available for synthetic tests, but should not be used for a direct comparison against the MARIN reference condition.

## Reference maneuver indices in L64 length units

The dimensionless MARIN turning indices can be compared directly with the L64 simulation by multiplying by 64 m:

| Metric | MARIN dimensionless | L64 equivalent |
|---|---:|---:|
| +35° Advance | 3.25 Lpp | 208.0 m |
| +35° Transfer | 1.36 Lpp | 87.04 m |
| +35° Tactical Diameter | 3.34 Lpp | 213.76 m |

These are reference values for the MARIN free-running full-load KVLCC2 condition. Before interpreting errors, verify the preset's hull/propeller/rudder particulars, water density, loading condition, sign convention and coefficient provenance. The benchmark reference is not automatically transferable to the thesis target ship.

## Important comparability limitations

1. The MARIN tests used a 1:45.714 model and the repository preset is 1:5; conversion above assumes Froude similarity and consistent geometry.
2. The source model's propeller and rudder arrangement and coefficient set must be checked against the upstream KVLCC2_L64 preset, not assumed identical solely from the name.
3. The source test included finite rudder application rate. The repository benchmark now models that rate, but still approximates the ramp with 0.1 s zero-order-hold substeps.
4. The two MMG implementations use different equation details and integrators. Their paired RMSE is diagnostic, not a replacement for comparison with measured reference traces.
5. The reference paper includes uncertainty intervals. Differences should be judged against both the reference uncertainty and numerical/time-step sensitivity, not a single arbitrary tolerance.


## Propeller equilibrium diagnostic

The upstream preset's equilibrium estimate at the same L64 approach speed is:

- `pymaneuvering.nps_from_u(3.568) = 4.3283616270 rps`
- initial surge-acceleration residual at this rate: approximately zero;
- direct MARIN-scaled rate: 3.4174394563 rps;
- initial surge-acceleration residual at the direct MARIN-scaled rate: -0.00726264796 m/s².

The automated full maneuver workflow uses the direct MARIN-scaled RPM by default and records the non-zero initial acceleration residual. The upstream equilibrium estimate remains an explicit diagnostic condition, because the upstream preset's propeller/thrust calibration and the MARIN model-test propeller point are not currently consistent. Do not claim exact reproduction of the MARIN propulsion point until the propeller open-water curve and resistance calibration are reconciled.


## Rudder and propeller configuration mismatch to preserve in interpretation

The MARIN free-running paper describes its horn-type rudder by **total lateral area** of approximately 136.7 m². The 2024 JMSE KVLCC2 main-particulars table and the upstream KVLCC2_L64 preset describe the **movable part** area as 112.5 m² full-scale equivalent (4.5 m² at 1:5 scale). The total horn-rudder area and movable profile area are different definitions; do not substitute one for the other without the rudder geometry breakdown.

The MARIN paper also states that its propeller was loaned from INSEAN. The upstream KVLCC2_L64 preset uses the MMG open-water polynomial coefficients `k_0=0.2931`, `k_1=-0.2753`, `k_2=-0.1359`. The available sources do not prove that the INSEAN propeller open-water curve is identical to this polynomial. The direct Froude-scaled MARIN RPM and the upstream preset's `nps_from_u` equilibrium estimate are therefore separate conditions, not interchangeable values.
