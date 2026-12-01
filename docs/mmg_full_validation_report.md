# KVLCC2_L64 full MMG benchmark validation report

## Run identity

- GitHub Actions: [MMG full benchmark validation, latest run 45790660449](https://github.com/297947/autonomous-navigation/actions/runs/45790660449)
- Latest run commit: `5413baedb0cf6c1b61393e316109aed843bb8866`
- Previous benchmark run: [45774133720](https://github.com/297947/autonomous-navigation/actions/runs/45774133720) (`fbc6f60cfd3df07595cc694f482ee72e1d9fcb8f`)
- Latest artifact ID: `15101339292` (61 files, 30 PNG plots, two time-step campaigns; ZIP contents independently checked)
- Result: **success**
- Python 3.11.18
- NumPy 2.4.6; SciPy 1.17.1
- pymaneuvering 2.0.1 at `fa732c558b6d2cbfced5583c60969140bfe4a630`
- ShipMMG 0.0.11 at `b004dab9cbfcfd9543ad7e74b95570c6e8aa3c0e`
- Local audited patch: `pymaneuvering-2.0.1-mmg-wake-fraction-parentheses-fix`

The workflow ran the repository regression suite (**103 passed**), applied the audited upstream patch, inspected the KVLCC2_L64 preset, ran full maneuvers at 0.25 s and repeated them at 0.5 s, validated maneuver completion, generated plots, and uploaded the artifact `mmg-full-benchmark-results`.

## Benchmark condition

| Parameter | Value |
|---|---:|
| Model | KVLCC2_L64 (1:5 model scale) |
| Lpp / B / draft | 64 / 11.6 / 4.16 m |
| Initial speed | 3.568 m/s |
| Propeller rate | 3.41744 rps |
| Propeller-rate source | Explicit Froude-scaled MARIN 15.5 kn benchmark RPM diagnostic |
| Rudder rate | 5.14296 deg/s |
| Turning rudder | 35 deg |
| Zig-zag | 10 deg / 10 deg |
| Zig-zag heading threshold | 10 deg |
| Rudder substep | 0.05 s |
| Rudder arm | x_R/Lpp = -0.5 |
| Durations | Straight 120 s; turning 600 s; zig-zag 800 s |

The initial pymaneuvering calm-water surge-acceleration residual at this explicitly scaled propeller rate is `-0.0045288403 m/s²`. The rate is retained as a literature-scaled diagnostic condition, not described as the model's exact equilibrium rate. The run summary records this residual and its source.

## Turning-circle results (dt = 0.25 s)

| Metric | pymaneuvering | ShipMMG | Relative difference (ShipMMG vs pymaneuvering) |
|---|---:|---:|---:|
| Advance at 90 deg | 204.041 m | 206.540 m | +1.22% |
| Transfer at 90 deg | 86.255 m | 87.446 m | +1.38% |
| Tactical diameter at 180 deg | 200.523 m | 201.841 m | +0.66% |
| Time to 90 deg | 82.524 s | 84.186 s | +2.01% |
| Time to 180 deg | 165.811 s | 170.104 s | +2.59% |
| Final speed at 600 s | 1.163 m/s | 1.148 m/s | — |

Both backends turned consistently in the commanded direction and exceeded 180 degrees within the 600 s horizon. The final unwrapped heading changes were approximately 595.65 deg (pymaneuvering) and 578.68 deg (ShipMMG).

## 10/10 zig-zag results (dt = 0.25 s)

Both independent closed-loop zig-zag simulations completed seven rudder reversals.

| Metric | pymaneuvering | ShipMMG |
|---|---:|---:|
| Rudder reversals | 7 | 7 |
| Maximum overshoot angle | 13.884 deg | 13.649 deg |
| Final speed at 800 s | 2.737 m/s | 2.740 m/s |
| Maximum absolute yaw rate | 0.01301 rad/s | 0.01318 rad/s |

Individual overshoot angles:

- pymaneuvering: 7.508, 8.993, 13.884, 8.830, 13.117, 8.497, 12.802 deg.
- ShipMMG: 5.249, 13.649, 9.272, 13.151, 8.753, 12.681, 8.691 deg.

The two backends' independent zig-zag controllers are evaluated separately for overshoot. For paired RMSE diagnostics, the pymaneuvering-generated rudder schedule is replayed unchanged on ShipMMG. That long-horizon paired schedule produces a large position RMSE (931.18 m) and heading RMSE (87.14 deg) because the different models accumulate phase/trajectory divergence over 800 s. These RMSE values are not physical-error scores and should not be used to rank the models.

## Straight-run results (dt = 0.25 s)

Both backends maintained zero heading change and zero yaw rate over 120 s. Their final speeds were 3.2404 m/s and 3.2406 m/s respectively. Paired RMSE: position 0.00951 m; surge 0.000167 m/s.

## Time-step sensitivity: 0.25 s vs 0.5 s

| Metric | Backend | dt 0.25 s | dt 0.5 s | Relative change |
|---|---|---:|---:|---:|
| Advance 90 deg | pymaneuvering | 204.041 m | 204.193 m | +0.0745% |
| Transfer 90 deg | pymaneuvering | 86.255 m | 85.762 m | -0.5716% |
| Tactical diameter | pymaneuvering | 200.523 m | 200.109 m | -0.2065% |
| Advance 90 deg | ShipMMG | 206.540 m | 206.539 m | -0.00046% |
| Transfer 90 deg | ShipMMG | 87.446 m | 87.447 m | +0.00015% |
| Tactical diameter | ShipMMG | 201.841 m | 201.840 m | -0.00015% |
| Maximum zig-zag overshoot | pymaneuvering | 13.884 deg | 13.855 deg | -0.2082% |
| Maximum zig-zag overshoot | ShipMMG | 13.649 deg | 13.649 deg | -0.00079% |

For the tested outputs and this numerical setup, the 0.25 s and 0.5 s results are close. This is a two-step sensitivity check, not a formal convergence proof; a smaller step and/or a higher-order independent reference would be needed for a stronger convergence claim.

## Interpretation and limitations

1. This validates that the pinned open-source backends, parameter adapter, actuator-rate schedule, full maneuver runners, metric extraction and plot generation execute end-to-end on the KVLCC2_L64 benchmark.
2. The two backends do not implement identical MMG details: the wake-fraction formulations differ, and their integrators differ (pymaneuvering's body-velocity Euler increment plus trapezoidal earth-position update versus ShipMMG's SciPy RK45). Their maneuver metrics should therefore be compared as implementation cross-checks, not assumed equal.
3. ShipMMG's paired mapping is limited to x_R/Lpp=-0.5 because the inspected pymaneuvering yaw-moment equation hard-codes this arm. This must be revisited for a target ship with another rudder position.
4. The preset is KVLCC2_L64, not the thesis target vessel. No claim is made that these KVLCC2 metrics validate the target ship.
5. No independent MARIN raw model-test time histories have yet been incorporated for direct trajectory/overshoot validation. The scaled speed/RPM/rudder-rate inputs are a literature-based diagnostic condition, not a substitute for calibration against raw experimental data.

## Acceptance checklist

- [x] Install pinned upstream pymaneuvering and ShipMMG
- [x] Apply and record the audited upstream wake-fraction patch
- [x] Run repository tests (103 passed)
- [x] Run 120 s straight trials on both backends
- [x] Reach 90- and 180-degree turning-circle metrics on both backends
- [x] Complete 10/10 zig-zag with at least two reversals on both backends
- [x] Generate 15 plots for each time-step campaign (30 total)
- [x] Run 0.25 s / 0.5 s time-step sensitivity campaign
- [ ] Calibrate/validate against independent raw MARIN model-test time histories
- [ ] Establish parameter uncertainty and sensitivity for KVLCC2 coefficients
- [ ] Obtain and validate the thesis target-ship particulars and MMG derivatives
