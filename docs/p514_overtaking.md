# P5.14 — Overtaking continuity and independent target scenarios

Run `python -m scripts.run_p514_overtaking --json-out results/p514_overtaking.json`.
Both switches default off. The P5.13 regression still expects review at 15 s.
No onboard control, regulatory certification or measured traffic is involved.

## What changed

- Set `ContinuationPolicy.continue_overtaking=True` for a previously unambiguous
  overtaking encounter acquired on fresh potential-risk evidence. Preserve the
  initial action reference and the existing duty latch as instantaneous risk
  changes. Check exact committed own history, target innovations, episode
  limits, heading, speed, ID, and observation times. A current bearing near
  the stern-sector boundary can retain the same confirmed own give-way duty.
  Doubt cannot establish a stand-on privilege or acquire a fresh episode.
  See [USCG Navigation Rules Handbook, Rule 13](https://www.navcen.uscg.gov/sites/default/files/pdf/navRules/Handbook/Nav%20Rules%20Handbook_Corrected_08-12-2024.pdf).
- Pass a `ManeuverEnvelope` to `run_closed_loop` for independent simulation.
  Preserve all CV gates. Reuse the tracker CTRV transition with fixed turn
  inputs for 10 s then tangent motion, and separately integrate a linear speed
  reduction for 10 s then coast. Check ±5 degrees and 20% reduction over
  the full 100 s horizon. Only retain candidates clear for each peer in
  every branch, using original CV ranking and unchanged uncertainty bounds.
  No motion probabilities, future truth, or other vessel's commands enter
  selection. The alternatives do not cover all possible maneuvers.
- Require the hold trajectory to clear the additional branches before
  release. In the single-target fixture a synthetic exact-state observer
  checks forward separation along the target heading beyond both hull
  radii plus 5 m and 12 m padding, and radial opening above 0.1 m/s at
  two successive 10 s samples. It supplies synthetic evidence to the
  existing clearance guard. This does not establish no risk in real waters.

## Test scope

The cooperative case retains P5.13's simulated agreements and scheduled
external evidence from 160 s. In independent cases only own ship uses
MMG. The other ship follows a piecewise velocity script starting 140 m
ahead at 2.5 m/s. Disturbances are instantaneous at 35 s between planning
updates. The 20 degree case intentionally exceeds the 12 degree heading
bound, so the last committed sample should be 34 s. Halt freezes simulation.
The original 11-action grid is compared with 19 actions including ±55 and
±65 degree heading references. These are desired headings, not rudder
commands. All actuator, motion, water and hull constraints remain in force.
These fixtures test open water, without wind or current.

| Case | Last committed time | Release | Minimum hull-circle gap | Result |
|---|---:|---:|---:|---|
| Cooperative | 282 s | 162 s | 23.60 m | Rejoined |
| Original grid, four branches | 0 s | — | — | No robust action |
| Constant target | 280 s | 180 s | 18.12 m | Rejoined |
| Speed drops to 2 m/s | 280 s | 150 s | 25.91 m | Rejoined |
| Course changes +5° | 160 s | — | 23.47 m | Review, duty retained |
| Course changes +20° | 34 s | — | 35.24 m | Heading error halt |

At 160 s after the 5° disturbance, the instantaneous geometry suggests
a possible role reversal near the stern-sector boundary. The controller
does not grant itself stand-on status or claim completion. In the two
completed independent cases peak cross-track errors exceed 100 m.
The grid was expanded after inspecting the fixtures. Results are
regressions on selected synthetic inputs, not estimates of reliability.
