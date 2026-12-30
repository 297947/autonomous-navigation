# P6.6.3 | Adaptive hold lengths and shifted primal initialization

[Recorded experiments](../results/p663_adaptive.json) compare with the
[fixed P6.6.2 fallback](p662_blocking.md). Use the existing mpc-casadi extra.

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p663_adaptive.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p663_adaptive > results/p663_adaptive.json

## Policy

Set adaptive_preview=True together with long_preview, channel_nmpc and the
full hybrid width. The short tracker still runs first. If all short proposals
fail, take the same ranked guide as P6.6.2. Compare the current preferred
P5 worst expanded gap with own hull bounding radius. This is an experimental
resolution heuristic and never changes the required gap.

* Below one radius, or with an immediately preceding verified long solution,
  start with 4 s tail holds and retry at 2 s.
* Otherwise start at 8 s and retry at 4 s.

The first 12 seconds remain individually controlled. A finer cold attempt
uses the centered position guess from P6.6.2 when the guide exceeds the
buffered disk limit. Each attempt keeps all 100 one-second integration
steps, the same two reserve checks, traffic branches, actuator limits and
channel constraints. No iteration budget is increased per solve. A retry
can increase total runtime. Both failures lead back to the existing temporary
following gate or review halt.

## Primal initialization

Store only the expected next prefix endpoint and the unexecuted commands
of a verified long preview, padded with its final command. Require exact
target identity, time, own state and actual actuator agreement. A stale
solution cannot initialize a later cycle. At each new hold boundary, sample
the shifted command and limit the change to the exponential servo region.
Integrate numeric MMG from the observed state, keeping heading continuous
across angle wrap. Pass the resulting state and move arrays to IPOPT as
initial values. Do not reuse dual variables or send cached commands to the
simulation. Current observations determine the new ranking, separating
planes and independent checks. The retry discards the previous solution.

## Paired tests

Use deterministic P6.5 fixtures. Generate one verified preview, take the
10 s numeric state and a fresh synthetic constant-velocity observation.
The initial crossing solve uses 4 s centered holds. The other first solves
use 8 s holds. Reassess each snapshot independently. If P5 ranks a guide,
compare fresh and shifted initialization on the identical 4 s grid. These
pairs isolate initialization and do not model duty continuity. The separate
rolling runs retain encounter memory and the P6.6.2 synthetic early risk
evidence, absent clearance and 24-cycle cap.

| Second fix | Fresh iterations | Shifted iterations | Required gap (m) | Shifted worst gap (m) |
|---|---:|---:|---:|---:|
| Head-on | 25 | 24 | 28.09 | 30.01 |
| Crossing | 35 | 25 | 30.60 | 40.02 |
| Slow peer | review | review | — | — |

The slow peer's second snapshot returns no preferred action before either
solve. In both completed pairs the two worst gaps agree within 0.001 m.
These are single paired observations. Iteration counts exclude the extra
numeric initialization pass and do not establish a wall-time improvement.

## Rolling results

| Initial spacing (m) | Peer | P6.6.2 halt (s) | Adaptive halt (s) | Peak XTE (m) | Verified long solves / attempts |
|---:|---|---:|---:|---:|---:|
| 140 | steady | 0 | 0 | 0 | 0 / 2 |
| 300 | steady | 110 | 110 | 10.67 | 0 / 2 |
| 400 | slows | 100 | 100 | 16.34 | 1 / 3 |

All three cases retain responsibility and halt for review. All six failed
attempts reach the iteration cap. The two steady cases have no verified
previous solution at the halt. In the third case the 90 s solve succeeds
with an 8 s tail after 47 iterations. The minimum predicted buffered bank
margin is 0.010 m. At 100 s the shifted 4 s solve and centered 2 s retry
both reach the cap. Neither halt times nor peak executed lateral errors
improve. This result supports keeping the mode opt-in. The next diagnostic
should separate feasibility of the fixed P5 separating planes and bank
bounds from numerical convergence before adding further retries.
