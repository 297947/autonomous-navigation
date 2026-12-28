# P5.1: target tracking, nominal path screening and vessel profile factory

This increment extends P5.0 on the stacked development PR. Research simulation only.
It does not implement COLREGs encounter responsibility, operational safety decisions,
validated dynamic ship domains, NMPC or autonomous control.

## Tracking interface

`shipnav.local_planner.target_tracking` provides bounded ordered histories per target,
explicit observation/receipt/forecast timestamps on a shared clock, and the following
prediction models:

- CV: constant ENU ground velocity, analytically propagated.
- CTRV: constant course-over-ground turn rate and speed; rate is derived from the
  last two valid course vectors using wrapped angular difference. A short-turn-rate
  ambiguity, low ground speed, excessive observation gap, excessive rate or lack of
  history falls back explicitly to CV. Ground course is not vessel heading or yaw.
- CV_KALMAN: four-state position and ground-velocity Kalman filter with full explicit
  observation covariance, Joseph-form update and configurable process acceleration
  prior. Missing/degenerate covariance or insufficient history falls back to CV.
  No default measurement covariance is fabricated. CTRV covariance is conditional
  on the estimated course-turn rate; its uncertainty is not yet propagated.

All time/horizon/rate/innovation settings are caller-supplied research configuration,
not operational thresholds. Time ordering prevents duplicate/late data from
overwriting history. Future and old observations are rejected. Stale or absent
tracks remain unknown. An optional CV position-innovation threshold quarantines a
track rather than treating an implausible measurement as clear. This simple gate
may flag real manoeuvres; validated association and reacquisition are future work.

`predicted_traffic_screen.py` compares the predicted target chords to an explicit
own-ship constant-ground-velocity trajectory and geometry-dependent circular
envelopes. It requires prediction coverage from now to the requested horizon
and checks closest separation inside every chord, not only at sample times.
Incomplete coverage, invalid data and unknown hull envelopes are unknown.
This is nominal piecewise-linear geometry; it does NOT incorporate covariance
into clearance, actual curved swept hull, own-ship dynamics, traffic completeness,
or collision probability.

### Synthetic benchmark

Run from repository root:

```bash
python scripts/run_p51_prediction_benchmark.py --json-out results/p51_prediction_synthetic_summary.json
```

Two noise-free observations at 0 and 10 s; forecast from 10 s over 40 s.
Analytic trajectories are synthetic test fixtures, not AIS or field data.

| Scenario | CV final error (m) | CTRV final error (m) |
|---|---:|---:|
| Constant straight motion | 0 | 0 |
| Constant course turn (0.03 rad/s) | 115.276 | ~0 (floating-point precision) |
| Constant acceleration (0.05 m/s²) | 40 | 40 |

The turning case follows the exact CTRV assumption and therefore demonstrates
equation/coordinate correctness, not broad superiority. The acceleration case
demonstrates a shared failure mode. The tests also compare CV Kalman filtering in
one reproducible noisy straight-motion case; real noise, maneuver changes,
missing/irregular observations and multi-model predictive calibration remain needed.

## Vessel profiles

`vessel_profile.py` contains immutable profile descriptors, typed backend
specifications, a hydrostatic consistency record, source and evidence labels,
scale, limitations and optional operating metadata. Numeric parameters still need
ship/loading-specific establishment; metadata limits are not actuator enforcement.

`vessel_registry.py` provides named registry entries for the existing KVLCC2_L64
upstream benchmark and M1102 Table 36 reference. Optional upstream installation is
lazy; a missing dependency is an error, never silent substitution. The M1102
profile selects physical resistance and the figure-13-consistent equation branch,
and records the 11.6 deg/s Table 36 reproduction command interpretation separately
from the published model-scale rate. It remains a model-scale benchmark.

`cargo_profiles.py` moves the existing numerical cargo builder (including its
constants and resistance/powering logic) unchanged from
`scripts/run_target_conditional_mmg_sensitivity.py` into the installable package.
The original CLI imports the equivalent builder. `prepare_cargo_profile` accepts
explicit source files, seed, sample count/index, water domain, depth ratio, and
operating mode, regenerates the existing empirical inputs, and freezes the
resulting single-screw configuration for factory creation. It also returns the
prior draw and resistance/operating-point metadata. Full-scale actual hull shape,
engine/gearbox, shallow-water sway/yaw, bank and squat corrections are not identified.

Example (repository root; explicit input files):

```python
from pathlib import Path
from shipnav.ship_model.cargo_profiles import prepare_cargo_profile
from shipnav.ship_model.model_factory import VesselModelFactory
from shipnav.ship_model.vessel_registry import benchmark_registry

registry = benchmark_registry()
prepared = prepare_cargo_profile(
    profile_id="cargo_1000t_seawater_draw0",
    design_basis=Path("data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"),
    dataset_path=Path("data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv"),
    propeller_coefficient_path=Path("data/empirical_priors/wageningen_b_series_re2e6.csv"),
    random_seed=20261210, sample_count=1, sample_index=0,
    water_domain="seawater",
)
registry.register(prepared.profile)
factory = VesselModelFactory(registry)
cargo = factory.create("cargo_1000t_seawater_draw0")
m1102 = factory.create("m1102_table36")
```

Both expose the existing ShipDynamicsModel.step interface with different physical
parameters and scale. No backend invents a navigation-envelope LOA from Lpp or
source reported length. The profile's optional navigation geometry has to be supplied
explicitly with matching loading; the prepared cargo example intentionally leaves it
unknown. The registry is in-memory; a versioned serialization/import pipeline,
per-parameter evidence/uncertainty ledger integration and cross-profile field
validation are follow-up work. The existing data ledgers are unchanged.

## Regression evidence

Focused local test command:

```bash
PYTHONPATH=src:. python -m unittest discover -s tests -p 'test_p5*.py' -v
```

The first local run of the complete P5-focused suite had 30 passes and one
optional KVLCC2 real-backend skip (upstream not installed); the dispatch path is
unit-tested. M1102 and prepared cargo use actual dynamics, including freshwater
loading with fixed RPM / resistance at H/T=1.2. The original and refactored cargo
runner also produced equal full result dictionaries for a one-draw 120 s campaign
(each of four manoeuvres) in seawater and freshwater fixed-RPM H/T=1.2.
This is regression evidence for the moved code, not a new experimental validation
of the physical models. Full repository CI is independent.

## Next acceptance increment

P5.2: rule applicability and encounter classification with explicit visibility,
vessel status, heading/course distinction, local/narrow-channel restrictions and
unknown cases. Continue P5.3 oriented hull/swept domains and explicit use of
calibrated prediction uncertainty. Compare CV/CTRV/filter against additional
maneuvering scenarios and real, authorized AIS tracks before operational claims.
Adaptive model selection, constant-acceleration prediction and turn-rate
uncertainty are not yet implemented. Retain separate evidence for each selected
ship profile; do not assert multi-ship physical validation from interface tests.
