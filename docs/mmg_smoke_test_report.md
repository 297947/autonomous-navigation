# MMG real-backend smoke report

## Run identity

- GitHub Actions run: [45756664231](https://github.com/297947/autonomous-navigation/actions/runs/45756664231)
- Repository commit: `86b020f91e61af06c7c1995c730e904f965e0fcc`
- Workflow conclusion: success
- Python: 3.11.18
- NumPy: 2.4.6
- SciPy: 1.17.1
- pymaneuvering: 2.0.1
- ShipMMG: 0.0.11

## Vessel and input condition

| Parameter | Value |
|---|---:|
| Preset | KVLCC2_L64 |
| Lpp | 64 m |
| Breadth | 11.6 m |
| Draft | 4.16 m |
| Initial surge speed | 3.85 m/s |
| Propeller rate | 4.6704574731 rps |
| Propeller-rate source | pymaneuvering `nps_from_u(3.85)` |
| Initial pymaneuvering surge-acceleration residual | 2.7065948980e-18 m/s² |
| ShipMMG rudder position | x_R/Lpp = -0.5 |
| Output interval | 0.5 s |

The preset is a 1:5 scale KVLCC2 model. It is not the thesis target ship.

## Trial scope

This run used a two-second horizon for each maneuver, with a 5-degree rudder for turning and zig-zag, and a 10-degree zig-zag heading threshold. It verifies that both real backends accept mapped parameters and complete numerical integration, and that CSV/JSON/plot outputs can be generated.

The zig-zag trial did **not** reach its 10-degree threshold: both switch-event arrays are empty. The turning trial reached only about 0.0764 degrees in pymaneuvering and 0.0479 degrees in ShipMMG. Consequently, this run does not provide a turning-circle Advance/Transfer/Tactical Diameter validation or a real zig-zag overshoot result.

## Paired trace differences

| Trial | Position RMSE | Heading RMSE | Surge RMSE | Yaw-rate RMSE |
|---|---:|---:|---:|---:|
| Straight | 0.00395570 m | 0 deg | 0.00459528 m/s | 0 rad/s |
| Turning (2 s) | 0.00724626 m | 0.01455154 deg | 0.00900865 m/s | 0.00032906 rad/s |
| Zig-zag (2 s; no switch) | 0.00724626 m | 0.01455154 deg | 0.00900865 m/s | 0.00032906 m/s | 0.00032906 rad/s |

The turning and zig-zag errors are identical because the zig-zag rudder never reversed during this two-second smoke horizon; both inputs remained at the same initial rudder angle.

These RMSE values are implementation-difference diagnostics over a very short interval. They do not establish physical accuracy or validation against model-test/sea-trial data.

## Outputs

The workflow uploaded the `mmg-integration-results` artifact containing:
- benchmark parameter JSON;
- paired CSV traces and control schedules;
- per-maneuver and overall JSON summaries;
- 15 PNG plots (trajectory, heading, surge, yaw rate and rudder for each maneuver).

## Acceptance status

- [x] Install pinned pymaneuvering and ShipMMG packages
- [x] Run complete repository tests (90 passed)
- [x] Run real pymaneuvering smoke integration
- [x] Run real ShipMMG integration through the paired runner
- [x] Generate CSV, JSON and PNG artifacts
- [ ] Complete 90-degree and 180-degree turning-circle metrics
- [ ] Complete at least two zig-zag rudder reversals per backend
- [ ] Compare with trusted model-test or sea-trial reference data
- [ ] Validate the thesis target-ship MMG parameters

The next full maneuver campaign is defined in `.github/workflows/mmg-validation.yml`.
