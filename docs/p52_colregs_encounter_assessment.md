# P5.2 — encounter classification and responsibility candidates

Status: implemented for **offline research simulations**, 2026-12-28.
This is a rule-applicability and candidate-label layer, not a decision that
navigation is safe, a regulatory compliance certificate or a vessel controller.

## Scope and primary rule reference

Reference: US Coast Guard Navigation Center, [Navigation Rules Handbook
(International and Inland, corrected 2024)](https://www.navcen.uscg.gov/sites/default/files/pdf/navRules/Handbook/Nav%20Rules%20Handbook_Corrected_08-12-2024.pdf)
and [amalgamated navigation rules](https://navcen.uscg.gov/navigation-rules-amalgamated).
Use the **International** text for this work package. The implemented scope is
deliberately narrower than the legal scope of the rules: international open
water, vessels in sight of one another, ordinary power-driven vessels underway.
The caller must provide these facts; AIS presence is not proof of visual contact.
Rules 9, 10, 18, 19, local/inland regulations, and special/prioritized vessel
status require a separate applicability/decision layer. An unsupported
situation is unresolved, never a grant of right of way.

| Model feature | Rule basis | Interpretation |
| --- | --- | --- |
| Risk evidence | 7 | No nominal screen overlap is not a determination of absence of collision risk. Doubt remains flagged. |
| Overtaking | 13 | Consider stern aspect of the overtaken vessel first; more than 112.5 degrees from its bow. Overtaking responsibility persists until explicitly confirmed past and clear, including changed bearings. Doubt on own overtaking gives a conservative candidate; doubt about target overtaking never grants own stand-on. |
| Head-on | 14 | Reciprocal or nearly reciprocal course, mutual near-ahead aspect and collision risk/doubt; both have responsibility. A configurable ambiguity margin is a conservative candidate, not a statutory angular definition. |
| Crossing | 15, 16 | Starboard-side target: own give-way candidate; port-side reciprocal crossing: own stand-on candidate. Require forward course-ray intersection and non-ambiguous relative sides. |
| Stand-on | 17 | Conditional stage is supplied externally: initially keep course/speed; may act when the give-way vessel is not acting appropriately; must aid avoidance when give-way action alone cannot avert collision. Unknown stage is flagged for assessment. This layer neither determines the transition nor implements all Rule 17 restrictions. |

No helm or speed commands, right-of-way claims, COLREGs enforcement, or
emergency manoeuvre generation are provided. Rule 13's application is not
conditional on a positive CPA-screen result. Rule 14/15 candidates are
conditioned on supplied risk evidence. Rule 7 itself is not implemented.

## Interface and coordinates

`shipnav.local_planner.colregs` takes immutable observations and an explicit
`EncounterConfig` (no vessel-specific parameters embedded).
All positions and ground velocities use common local ENU in m and m/s;
headings are radians counterclockwise from east. Positive relative bearing is
port, negative starboard. Heading is independent of ground course. Fresh
observations are aligned to assessment time using constant ground velocity.
Do not substitute body-fixed or through-water velocities for ground velocities.
Heading is not extrapolated or replaced with ground course if unavailable.
The method uses planar point/reference positions and finite uncertainty
bands, not actual navigation lights/aspect detection, true visual observations,
or inferred navigation context.

The synthetic fixture config chooses 10 s maximum age, 0.2 m/s minimum
course speed, 0.05 m/s minimum closing speed, 10-degree near-ahead and
reciprocal/parallel tolerances, 20-degree maximum heading-course difference,
and 2-degree bearing/course uncertainty bands. These are engineering
test assumptions, not legal thresholds or calibrated operational tolerances.
The 112.5-degree stern-sector boundary is from Rule 13(b). All remaining
thresholds must be investigated using sensor uncertainties and traffic data.

Example of the interface (the supplied labels must be established independently
in a simulation or appropriate evidence system):

```python
from shipnav.local_planner.colregs import (
    EncounterAssessor, EncounterConfig, EncounterContact, EncounterVessel,
    NavigationContext, NavigationRegime, VesselStatus, Visibility,
    risk_evidence_from_screen,
)

config = EncounterConfig(10, 0.2, 0.05, 10, 10, 10, 20, 2, 2)
assessor = EncounterAssessor(config)
# timed_target and screen_report come from matching P5 snapshots
target = EncounterVessel.from_timed_target(
    timed_target, status=VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY
)
context = NavigationContext(
    NavigationRegime.INTERNATIONAL_OPEN_WATER,
    Visibility.IN_SIGHT,
    risk_evidence_from_screen(screen_report.status),
)
# own_vessel is an EncounterVessel with explicit ground velocity and heading
assessment = assessor.assess_all(
    own_vessel, (EncounterContact(target, context),), now_s=simulation_time
)
```

The P5.0 and P5.1 screens share ScreenStatus. Potential => potential risk
evidence, unknown => doubt, nominal clear => nominal clear only. The
independently assessed no-risk label is not produced by either screen;
it must be supplied independently. Unknown input, stale/future timestamps,
inconsistent heading/course, coincident positions and unresolved geometries
return explicit reasons and review flags. Labels are not a substitute for
risk/visibility/status evidence. Caller must match IDs, timestamps and sensor
reference points when composing the stages.

## History and multi-contact review

Keep a single EncounterAssessor across a simulation. It keys Rule 13 history
by the unordered pair of stable vessel IDs. It retains the overtaker identity
when roles would otherwise change, even after closest approach; missing
contact or out-of-scope context raises a review flag while retaining history.
Only explicit `confirm_past_and_clear(..., assessed_at_s=...)` releases it;
the caller is responsible for providing verified clearance. Out-of-order
assessment does not overwrite valid history. History is memory-only, not
persistent across restarts; stable track identity and duty restoration are
integration requirements. The multi-contact result lists pairwise duties,
mixed give-way/stand-on requirements, unresolved and missing latched
contacts. More than one active duty requires joint review; no pairwise
priority hierarchy, trajectory arbitration or multi-target guarantees.

## Reproduction

```bash
PYTHONPATH=src:. python -m unittest discover -s tests -p 'test_p52_colregs.py' -v
PYTHONPATH=src:. python scripts/run_p52_encounter_benchmark.py \
  --json-out results/p52_encounter_synthetic_summary.json
```

The 11 deterministic scenarios exercise the P5.0 screen-to-rule interface,
head-on, crossing, overtaking, missing/stale data, nominal-clear-only,
doubt, restricted visibility and narrow-channel handoff. The same run
checks joint multi-contact review. The unit suite separately tests boundary
doubt, temporal history, invalid input, coordinate transforms and Rule 17
stages. These are synthetic regression fixtures, not a measured encounter
classification accuracy or real AIS/sea-trial validation.

Next: P5.3 oriented hulls and uncertainty-aware dynamic ship domains using
profile geometry, loading condition, speed and manoeuvrability; then
candidate trajectory feasibility and multi-vessel simulation. Inland
jurisdiction and channel-specific rules must be researched as separate
work before an inland application is considered complete.
