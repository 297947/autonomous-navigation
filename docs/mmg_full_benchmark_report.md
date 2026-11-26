# MMG full KVLCC2_L64 benchmark report

## 1. Run identity

- Workflow: [MMG full benchmark validation #45757948899](https://github.com/297947/autonomous-navigation/actions/runs/45757948899)
- Commit: `bddbc8f3fca1f5362bd9371c8348a098a580943d`
- Result: **workflow success; full maneuver completion gates passed**
- Python: 3.11
- Preset: `KVLCC2_L64` (the 1:5 scale KVLCC2 model supplied by pymaneuvering)
- Upstream backends: pymaneuvering 2.0.1 and ShipMMG 0.0.11

## 2. Initial condition and trial schedule

| Quantity | Value |
|---|---:|
| Lpp | 64 m |
| Breadth | 11.6 m |
| Draft | 4.16 m |
| Initial surge speed | 3.85 m/s |
| Propeller rate | 4.6704574731 rps |
| Propeller-rate source | `pymaneuvering.nps_from_u(3.85)` |
| Initial pymaneuvering surge acceleration | 2.7066e-18 m/s² |
| Rudder arm | x_R/Lpp = -0.5 |
| Output interval | 1 s |
| Straight duration | 120 s |
| Turning duration | 600 s at 35° |
| Zig-zag duration | 800 s at 10°/10° |

## 3. Turning-circle results

Both backends reached 90° and 180° heading-change milestones.

| Metric | pymaneuvering | ShipMMG |
|---|---:|---:|
| Advance at 90° | 138.13 m | 177.08 m |
| Transfer at 90° | 56.90 m | 79.73 m |
| Tactical Diameter at 180° | 145.66 m | 188.81 m |
| Time to 90° | 53.98 s | 64.58 s |
| Time to 180° | 116.64 s | 129.88 s |
| Final heading change at 600 s | 823.43° | 773.21° |
| Final speed | 1.315 m/s | 1.569 m/s |

The two implementations complete the same nominal 35° turning condition but predict materially different maneuver dimensions and times. For example, ShipMMG's 180° Tactical Diameter is about 29.6% larger than pymaneuvering's result. This difference must be investigated against trusted KVLCC2 model-test/reference data and the two upstream equation implementations; neither backend is designated ground truth.

## 4. Independent 10°/10° zig-zag results

The independent threshold-triggered trials completed 13 rudder reversals in pymaneuvering and 10 in ShipMMG.

| Overshoot metric | pymaneuvering | ShipMMG |
|---|---:|---:|
| First overshoot | 3.89° | 3.60° |
| Second overshoot | 5.50° | 10.59° |
| Maximum overshoot over run | 7.65° | 11.67° |
| Rudder reversals | 13 | 10 |
| Final heading change at 800 s | +16.17° | -21.12° |

The second overshoot differs materially between the implementations. The full benchmark acceptance script confirms only that each backend completed at least two reversals; it does not assert physical accuracy or a universal overshoot tolerance.

## 5. Paired schedule comparison

For straight, turning and zig-zag, the runner also replays the pymaneuvering-generated rudder schedule unchanged on ShipMMG. The resulting paired-trace RMSE values are:

| Paired schedule | Position RMSE | Heading RMSE | Surge RMSE | Yaw-rate RMSE |
|---|---:|---:|---:|---:|
| Straight, 120 s | 8.82 m | 0.00° | 0.170 m/s | 0.0000 rad/s |
| Turning, 600 s | 47.07 m | 31.61° | 0.330 m/s | 0.00230 rad/s |
| Zig-zag, 800 s | 1516.79 m | 111.09° | 0.459 m/s | 0.00665 rad/s |

The long-horizon paired zig-zag RMSE is particularly large because the control schedule is triggered by pymaneuvering's heading response and then replayed open-loop on ShipMMG. It is not a like-for-like comparison of each backend's own standard zig-zag response. Use the independent per-backend overshoot results for standard zig-zag maneuver metrics, and treat paired RMSE as a schedule-divergence diagnostic.

## 6. CI and artifact outputs

- Repository regression suite: **95 passed**
- Real upstream installation and simulation: passed
- Full turning-circle and zig-zag completion validator: passed
- Plot generation: 15 PNG files
- Artifact: `mmg-full-benchmark-results` (CSV, JSON, PNG and preset parameter JSON)
- Artifact ID: `15088039485`

## 7. Engineering conclusion and remaining work

The KVLCC2_L64 benchmark now has a reproducible, real-backend full maneuver run. This verifies that the current integration can execute complete turning-circle and 10°/10° zig-zag schedules and compute the required metrics.

It does **not** yet establish that either model reproduces physical KVLCC2 behavior. The observed differences are large enough that the next step must be source-backed benchmark comparison and parameter/equation review before using either backend as the thesis target-ship model.

Outstanding:
1. obtain trusted KVLCC2_L64 or correctly scaled full-scale reference values for turning and zig-zag;
2. verify the parameter provenance and scale conversion for every hydrodynamic coefficient;
3. investigate the different wake/thrust/rudder formulations and integration methods;
4. run time-step sensitivity (e.g. 1.0, 0.5 and 0.25 s);
5. only then calibrate and validate the thesis target vessel using its own sourced particulars and hydrodynamic derivatives.
