# P5.6 — Bounded encounter continuity and compatible-duty joint planning

## Motivation and scope

P5.5 deliberately halted the 30-second head-on replan when instantaneous
geometry became unclassified. P5.4 also measured each early action from the
current course, potentially asking for a new turn every time. P5.6 provides
an **opt-in offline research mode** that retains a previously unambiguous
action reference while continuously re-screening current traffic. It does
not add independent COLREGs legal interpretation, real emergency commands or
autonomous decision policies for the target vessels.

The default P5.2/P5.4/P5.5 modes are unchanged: Rule 13 retains its original
separate latch, and simultaneous active duties still require joint review
unless the compatible-duty mode is explicitly requested. Scope is still
international open-water, in-sight ordinary power-driven vessels, zero wind /
current, a parameterized own-ship MMG model and independently scripted target
truth. Freshwater exercises a conditional dynamics profile, not inland rules.

## 1. Bounded episode history

`src/shipnav/local_planner/encounter_continuity.py` defines
`ContinuingEncounterAssessor` and `ContinuationPolicy`. Only a fresh,
non-review, potential-risk head-on, crossing give-way or initial crossing
stand-on assessment can acquire an episode. Nominal clearance alone does not
acquire or release an episode.

The reference is the observed own heading, ground course, speed and acquisition
time. Maintain both original responsibility and the current instantaneous
assessment with its reason, rather than overwrite the latter. After every
actual simulator sample passes P5.5 MMG replay, static and independent synthetic
truth monitors, record the committed own motion. Continuation requires the
next own measurement to match that state, fresh target observations, unchanged
supported context, defined heading/course, target motion consistent with
explicit course/heading/speed bounds relative to the initial observation, and
bounded position innovation relative to the previous observation. These are
conditional scenario checks, not a real sensor fusion proof.

Do not reuse history on uncertain possible Rule 13 geometry, unsupported
scope, contradictory or conservative assessment evidence, target motion changes
outside the bounds, stand-on stage escalation, excessive age/gap, missing
contacts, changed observations at the same timestamp, or invalid/oversized
committed history. A rejected episode remains review-required; the simulator
halts rather than re-acquire the same episode implicitly. Before committing
another state, check age, observation gap, history capacity and own course
bound. The opt-in policy cannot suppress the original Rule 13 latch.

Only P5.5's current independent evidence and clearance guards can release a
pending episode in the simulation. A new plan is generated after a release;
all remaining episode references stay active until individually cleared.

## 2. Action reference, not accumulating turns

P5.6 extends the finite trajectory planner to measure early actions from
the episode reference and original deadline. The action history before the
current instant includes **committed** samples only, not previously predicted
samples. The projected suffix must freshly satisfy the action proxy and all
motion/static/dynamic traffic gates.

For head-on continuation the proxy requires the original early starboard
action and prevents prematurely undoing that change; it does not require a
new incremental turn every cycle. A bounded absolute candidate heading lattice
uses the oldest active episode's reference heading, while each individual
rule gate uses its own episode reference. No novel direction is authorized by
a historical role alone. Crossing give-way retains the original course/speed
action deadline and the straight-target-track crossing proxy; stand-on uses
the original course/speed reference and still requires review when the external
Rule 17 stage changes. The numerical thresholds are illustrative rather than
statutory or calibrated safety limits.

## 3. Compatible multiple active duties

Use `JointPlanningMode.COMPATIBLE_GIVE_WAY` explicitly. If more than one
active, unambiguous head-on / crossing give-way duty exists, the planner may
resolve **only** the pairwise aggregation's multiple-active-duty review
trigger by intersecting all candidate gates. Every selected candidate must
pass each current target's P5.3 expanded domain screen and rule proxy, sampled
MMG motion/actuator and static-water gates. Incomplete or unsupported evidence
still forbids any preference.

No automatic joint resolution for mixed stand-on / give-way responsibilities,
Rule 13 multi-duty conflict, unresolved or conservative assumptions, missing
latched/episode contacts, or stand-on escalation. If the common candidate
set is empty there is no conditional preference and no old trajectory reuse.
This is joint own-ship candidate selection against several targets, not
continuous optimization, inter-vessel negotiation or reciprocal target MMG
control. The original P5.5 replay and conservative circle/chord truth monitor
are independent of this research ranking.

## 4. Regression and reproducibility

```sh
python -m pytest -q tests/test_p56_joint_colav.py
python -m scripts.run_p56_joint_colav_benchmark --json-out results/p56_joint_colav_synthetic_summary.json
```

The 23 focused tests exercise episode acquisition, execution references,
deadline retention, action reversal, missing/changed evidence, expiry,
stand-on escalation, release, opt-in joint compatibility, empty candidate
sets and closed-loop replay. Named benchmark outcomes (synthetic settings;
explicit fixture clearance after 90 s for the first head-on and 120 s for the
second in the two-target case; 15 s rejoin prefix, 15 m / 8 degree criterion on
two consecutive recovery cycles):

| Fixture | Avoidance prefix | End state | Final cross-track (m) |
| --- | ---: | --- | ---: |
| P5.5 unchanged | 30 s | review at 30 s | 13.934 |
| P5.6 head-on | 30 s | rejoined at 270 s | 4.972 |
| P5.6 head-on | 10 s | rejoined at 255 s | 5.563 |
| P5.6 head-on | 5 s | rejoined at 255 s | 13.861 |
| Two head-on contacts | 30 s | rejoined at 315 s | 7.004 |

The latter scenario clears one pair at a time, retains the second pending
responsibility, and reports a positive conservative minimum hull gap on
committed chords. The shorter avoidance prefix is not inherently better:
the 5 s case has larger final cross-track error than the 10/30 s cases.
Additional fixtures test compatible head-on + crossing for a bounded prefix
(not completed avoidance), mixed stand-on review, no eligible joint candidate,
changed observed target motion, active target loss, no external clearance
(stays avoiding), history capacity violation and a shallow freshwater
profile. All expected halts and budget completions are distinct from route
rejoin or collision-avoidance success. No result is a safety certificate.

Per-cycle results retain original and instantaneous roles/reasons, reference
heading/course, number of committed samples, joint resolution label, selected
per-target rule and traffic gates, pending duties, clearance evidence and
the original P5.5 monitor/status metrics.

## 5. Next work and references

- Develop reciprocal multi-vessel dynamics/decision simulations and scenario
  diversity; investigate mixed-responsibility conflicts and feasible
  alternatives with external review where necessary.
- Validate encounter transitions, uncertainty coverage, vessel dynamics,
  manoeuvring constraints and environmental conditions against independent
  observations; expand inland/channel-specific rules separately.
- P6 symbolic MMG derivative parity, NMPC constraints and independent trajectory
  validation should consume these scoped interfaces and retain failure handling.

COLREGs Rules 7, 8 and 13–17 provide the broader continued-risk assessment and
responsibility context, not a specification for episode latching or proxy
thresholds. See the IMO convention overview:
https://www.imo.org/en/about/conventions/pages/colreg.aspx and USCG International
navigation rules: https://navcen.uscg.gov/navigation-rules-amalgamated.
