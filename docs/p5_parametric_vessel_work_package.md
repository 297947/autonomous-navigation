# P5 first increment and vessel-parametric architecture

Status: research baseline; first increment only. This work is stacked on the existing
ENC/ENU/MMG development branch, without changing the target-vessel evidence ledger.

## Decision

A ship-independent software architecture is distinct from a universal set of
hydrodynamic coefficients. Keep the project-level `ShipDynamicsModel` protocol and
the existing generic single-screw/single-rudder MMG backend. The 1,000 t displacement
cargo scenario remains a named, provisional parameter set and research case, not
a mandatory vessel or a physically identified full-scale vessel.

Reference: Yasukawa & Yoshimura (2015), *Introduction of MMG standard method for
ship maneuvering predictions*, DOI 10.1007/s00773-014-0293-y. The standard method
defines a common simulation method and a procedure for obtaining the ship-specific
coefficients through tests and analysis. Its KVLCC2 demonstration does not establish
universal ship coefficients.

### Configuration layers

1. Hull/loading geometry: identity, explicit provenance/basis, Lpp, LOA, maximum and
   hydrostatic breadth, draft, displacement mass, water density. Derived volume and
   implied block coefficient are consistency checks, not hydrostatic validation.
2. Backend configuration: inertia, added mass, hull derivative basis, resistance
   curve, propulsion/rudder architecture, open-water and wake characteristics,
   steering geometry/interaction, actuator limits. These inputs are source-specific
   or explicitly empirical. Recompute/re-identify dependent parameters if the hull
   or loading changes; never silently reuse a different vessel's coefficients.
3. Operating environment and limits: water depth, applicable depth/speed/drift domain,
   current, wind, conditions modelled and unmodelled. Do not extrapolate outside
   the backend's verified domain or silently substitute deep-water dynamics.
4. Navigation envelope: LOA and maximum breadth, bound on location-reference offset,
   configurable clearance and screening horizon. Do not substitute Lpp for LOA.
   This is geometry for risk screening, not a manoeuvrability or safety certificate.

Configuration is selected per simulation case; the immutable physical profile does
not continuously change merely because a ship moves. Dynamic loading/fuel/draft
changes require a deliberate parameter update and validity check. Architecture
changes (e.g. twin screw/rudder or thrusters) require the corresponding dynamics
implementation, not only altered numeric parameters.

## Implemented first increment

- `schemas/vessel.py`: immutable geometry/loading record and conservative hull
  envelope, SI units, positive finite values and mass/volume/block-coefficient
  consistency checks. It does not assemble or calibrate an MMG backend.
- `local_planner/traffic_screen.py`: timestamped target snapshots, constant
  ground-velocity time alignment, signed CPA and finite future-horizon CPA, multiple
  targets, size-dependent enclosing-circle separation plus caller-provided clearance.
  Invalid/stale/future/missing or inconsistent envelope information is reported as
  unknown, not clear.
- `tests/test_p5_traffic_screen.py`: head-on and crossing geometry, receding and
  equal-velocity contacts, timestamp alignment, horizon clipping, missing/invalid data,
  rotation invariance, duplicate IDs and ship-size effect, geometry validation.

No encounter rule or steering decision is inferred. A nominal separation does not
certify safety: covariance, acceleration, track continuity, tide/current variation,
bank effects, hull orientation, ship manoeuvrability and traffic completeness are
not evaluated by this baseline. Position and ground velocity must use the same ENU
reference and timestamp clock. A caller must supply an explicit location-reference
offset bound (zero only for a known rectangle-centred position); no default actual
ship dimensions or operational safety margin is provided.

## Next P5 work

1. Add observation history, timestamp uncertainty and track lifecycle, then compare
   CV with constant-turn-rate and/or filtered models on synthetic trajectories.
2. Establish explicitly applicable COLREGs rule domain (visibility, vessel status,
   encounter uncertainty, narrow-channel and inland/local rules). Implement
   head-on/crossing/overtaking responsibility classification, preserving ambiguous
   cases and distinguishing heading from course over ground.
3. Replace the circle baseline with oriented hull/ship-domain and predicted
   swept-envelope checks; make dimensions, tracking uncertainty and vessel-specific
   manoeuvring/response constraints inputs to risk assessment.
4. Produce repeatable two- and multi-vessel scenario experiments with no-contact,
   near-contact, missing/stale observations and changing targets. Integrate with
   COLAV only after coordinate and timing tests pass. No real-vessel operation.

## Parallel parametric MMG work

- Connect a vessel profile registry/factory to the existing backend protocol,
  with distinct benchmark and empirical-scenario profiles; do not change existing
  reference vessel source parameters.
- Define provenance per parameter, unit and sign conventions, scale and loading
  basis, correlated uncertainty, validity domain and evidence status. Distinguish
  displacement mass from DWT and empirical estimates from calibrated parameters.
- Preserve and review the 1,000 t cargo condition and its deep/shallow, speed-controlled
  and fixed-RPM runs. Explicitly flag missing shallow-water sway/yaw, bank,
  squat and engine/actuator dynamics.
- Regression-test each profile with independent turning/zig-zag and straight-running
  evidence. First demonstrate cross-profile use with the existing KVLCC2 and M1102
  benchmarks; keep model vs full scale explicit. Only then extend to different
  hull/load and propulsion architectures with appropriate source data.
- In P6, instantiate dynamics and actuator constraints from the selected profile;
  avoid hardcoded 1,000 t assumptions in the planner. Compare identical algorithms
  under several profiles, then held-out profiles within the declared model domain.
  Report limits and failures, not only successful trajectories.

The initial navigation envelope has separate hydrostatic and bounding breadths;
its radius is deliberately conservative for a centred rectangle. It is not a
validated dynamic domain or a recommendation for real-world navigation settings.
