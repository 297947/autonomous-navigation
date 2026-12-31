# P5.3 — parametric dynamic ship domains and conditional trajectory screening

**Status:** offline simulation work package; synthetic regression checks and
conditional MMG interface tests, not a field-validated navigation safety model.

## Evidence and method choice

Four-direction asymmetric ship domains with dynamic parameters are supported
as a modelling direction by Wang (2010),
[An Intelligent Spatial Collision Risk Based on the Quaternion Ship Domain](https://www.cambridge.org/core/journals/journal-of-navigation/article/abs/an-intelligent-spatial-collision-risk-based-on-the-quaternion-ship-domain/D05DA36B538161D60A67F1A8E9D89D83),
and Wang (2012),
[A Novel Analytical Framework for Dynamic Quaternion Ship Domains](https://www.cambridge.org/core/journals/journal-of-navigation/article/novel-analytical-framework-for-dynamic-quaternion-ship-domains/89248F37A9A214CEE198081ABE0EA9F6).
Du et al. (2021), [An empirical ship domain based on evasive maneuver and
perceived collision risk](https://doi.org/10.1016/j.ress.2021.107752), estimates
domain characteristics from AIS encounters and manoeuvring margin. Domain
parameters and shapes need empirical evaluation, not just geometric scaling.

P5.3 deliberately implements an **original conservative rectangular proxy**,
not those authors' formulae, a reproduced QSD, or a legal minimum passing
distance. The rectangular support function enables transparent, conditional
continuous-chord checks. No empirical domain coefficients or real cargo
stopping/turning data have yet been established.

## Profile-dependent domain sizing

The immutable input `DynamicDomainProfile` binds an explicit P5.1 vessel
profile ID and full `VesselGeometry` (LOA, maximum beam, Lpp, hydrostatic beam,
draft, displacement, density, loading ID and evidence basis) to an explicit
reference-point offset bound, a source-labelled `ManoeuvringScenario` with
matching profile/loading, and a `DomainPolicy`. The scenario also specifies a
condition ID, valid ground-speed upper bound, conditional braking deceleration,
and conditional turn-radius input. Both dimensional inputs and dimensionless
sizing factors are caller-supplied. Loading and water condition changes require
separate, correctly matched scenario evidence. The P5.1 factory does not
automatically imply an identified stopping distance, turn radius, LOA or max
beam. Do not copy a scenario to a changed hull/loading under the same IDs.

Using ground speed V, length overall L, max beam B, assumed scenario deceleration
a, response time tau, and conditional turn-radius input R, each body extent is:

- fore = L/2 + k_f L + V tau + V^2/(2a)
- aft = L/2 + k_a L
- port = B/2 + k_p B + k_R R
- starboard = B/2 + k_s B + k_R R

The deceleration term is a **conditional ground-speed proxy**; it is not a
hydrodynamically validated stopping model. Radius is a supplied conditional
input, not automatically inferred from vessel length or velocity. No
automatic shallow-water/bank/squat compensation or rule-priority-dependent
domain sizing is implemented. All shape factors are nonnegative and finite,
so the domain always includes the rectangular hull under the declared
geometry/reference assumptions. The reference-position offset bound is applied
separately as radial padding. On each segment the sizing speed is bounded by
the maximum of both endpoint ground speeds and the centre chord speed; an
out-of-scope speed or condition produces an unknown domain layer rather than
extrapolating.

## Pose, prediction and uncertainty contract

- Common ENU (metres, m/s), heading CCW from east; positive side is port.
- `DomainState.from_ship_state` consumes an MMG pose but requires explicitly
  supplied ENU ground velocity. Do not pass body-frame through-water velocity
  as ground velocity. The fixture rotates surge/sway only because zero current
  is explicitly assumed there.
- `VesselPath.from_prediction` consumes the existing P5.1 `TrackPrediction`,
  including its timestamped positions, velocities, envelope and position
  block of the 4x4 ENU covariance. It never infers heading from course or
  assumes zero heading error. Independent heading evidence must be matched
  to the precise target ID and prediction grid by the caller. Missing heading,
  excessive inter-sample rotation, or missing heading error in the expanded
  layer uses a heading-independent circumscribed envelope.
- Position expansion per vessel = k sqrt(lambda_max(P_position)) + an explicit
  residual error radius. If covariance is absent, the supplied radius must
  cover all position error. If the residual/error radius is unknown, the
  expanded layer is unknown unless a possible intrusion is already detected
  in other available intervals. k is a configurable scale, **not a probability
  or statistical confidence claim**. Covariance scope is retained; P5.1
  CTRV covariance is conditional on its estimated turn rate. The caller must
  account for unmodelled turn/current/acceleration, sensor/reference uncertainty,
  and between-sample interpolation error; a synthetic zero is not a real-world
  default. Heading error radius is similarly explicit, or all headings allowed.
  Combining separate vessel radii requires no independence assumption.
- Exact own/target grid matching, fresh observation times, complete horizon and
  bounded interval sizes are required; unknown tracks/hulls and inconsistent
  profile/hull binding fail closed at the affected layer.

## Screening logic

`screen_dynamic_domains` returns separate results for each contact:

1. hull vs hull: nominal conditional physical hull envelopes;
2. own asymmetric domain vs target hull: nominal conditional margin;
3. own asymmetric domain vs target hull with separate reference and position/
   heading uncertainty bounds.

For each interval assume piecewise-linear centre trajectories, shortest-arc
heading interpolation where unambiguous, and a fixed conservative maximum
shape for the segment. Rectangular projection support is the sum of the
extreme longitudinal and transverse projections. Each interval's centre
projection difference is bounded by the two endpoint projections; each
body's support is bounded by the maximum endpoint support plus its
circumscribed radius times the maximum angular deviation from the nearest
endpoint (clamped to radius). Reference and uncertainty padding are added.
When heading is unavailable or interpolation ambiguous, use a circumscribed
envelope across all headings for that interval. For the uncertainty layer,
the segment model assumes supplied endpoint bounds cover the interval (or
else a separately supplied residual bound must cover the extra error).

Candidate separating axes include endpoint hull axes, relative centre
directions and closest relative-chord direction, and both signs. A positive
lower bound on one axis proves separation for the **declared interpolated
scenario only**, including between sampled times; failure to establish it is
a possible intrusion, not proof of collision. This can be conservative
even for clear trajectories. The reported minimum axis-gap bound is not
Euclidean DCPA, the true minimum distance, collision probability, or exact
penetration depth. First possible segment start is not an impact time.
No actual continuous motion, future yaw, intersample uncertainty, trajectory
feasibility, traffic completeness or navigation safety is certified.

Layer aggregation: any potential => potential; otherwise any unknown =>
unknown; otherwise conditional nominal clear. The existing P5.2
`risk_evidence_from_screen` consumes this status and preserves the distinction
between clear nominal scenario and independent Rule 7 no-risk evidence.
Any detected possible intrusion is retained even if other segments are missing
uncertainty evidence; bounds from partial coverage are not reported as complete.
The target's own domain is not automatically added to the own domain (avoid
double-counting arbitrary margins); reverse the pair using a target-specific
domain profile to analyse peer criteria. The result is still a per-contact
screen, not multi-vessel manoeuvre arbitration, MPC, or a helm command.

## Reproduction and outcomes

```bash
PYTHONPATH=src:. python -m unittest discover -s tests -p 'test_p53_dynamic_domain.py' -v
PYTHONPATH=src:. python scripts/run_p53_domain_benchmark.py \
  --json-out results/p53_domain_synthetic_summary.json
```

21 focused tests cover sizing, binding, orientation/asymmetry, reference
offset, between-sample crossing and rotation, uncertainty, missing
evidence, invalid grids/speeds, P5.1/P5.2 integration and 120 seeded cases
compared to an independent vertex-SAT sample oracle. A dense-sample oracle
is not a proof for real continuous movement. Ten named benchmark scenarios
all match their expected synthetic classifications.

Example for an assumed 40 m × 8 m fixture, identical coefficients and
conditional braking deceleration 0.5 m/s²:

| Speed (m/s) | Fore (m) | Aft (m) | Port (m) | Starboard (m) |
| ---: | ---: | ---: | ---: | ---: |
| 2 | 38 | 24 | 8 | 10 |
| 4 | 54 | 24 | 8 | 10 |
| 6 | 78 | 24 | 8 | 10 |

Parallel 17 m centre separation: P5.0 circular bound reports potential
conflict; P5.3 oriented hull layer proves a 10 m axis gap on the declared
straight chords, and the own-domain layer has 6 m gap. Inflating uncertainty
can change the expanded result to potential conflict. These deliberately
constructed cases show changed model behaviour, not estimated field
accuracy, a recommended passing distance or a guarantee of safety.

The runner also constructs two **existing** empirical cargo configurations
through `prepare_cargo_profile`, uses explicit assumed LOA 51.5 m/max beam 9 m
and separate synthetic manoeuvre inputs, advances each actual conditional MMG
backend for 10 s with zero current, and sends their poses through P5.3. The
cargo configurations retain 3.0 m seawater and 3.075 m freshwater draft
(H/T=1.2 shallow-resistance case). The 0.5 versus 0.3 m/s² decelerations are
synthetic sensitivity assumptions, not calculated shallow-water effects.
The shape changes because the supplied scenario changes, not proof that the
shallow-water model predicts braking. No existing MMG coefficients are altered.

Next: identify/calibrate manoeuvring envelopes from source-compatible
turning and stopping simulations/trials, include additional environmental
effects only with evidence, and connect the layer to P5.4 candidate
trajectory feasibility and P5.5 multi-vessel closed-loop tests. Independent
real traffic/physical validation remains open.
