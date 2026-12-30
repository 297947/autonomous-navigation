# P6.5.4 | Switching from following to lateral tracking

[Recorded cases](../results/p654_hybrid.json) and [straight baseline](p653_following.md).
Use the same CasADi extra as the rolling experiment.

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p654_hybrid.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p654_hybrid > results/p654_hybrid.json

## Decision and validation

The opt-in hybrid policy covers a single straight leg and a single active
overtaking duty. The observer, synthetic potential-risk evidence, absence of
clearance, small and large designs, actuator bounds, 35 s slowdown and
24 ten-second cycles match P6.5.3. Only current observations enter planning.

1. Test whether zero rudder and minimum shaft could match the observed
   longitudinal speed within 600 s. Reject continued closing at that speed,
   a timeout, or exhaustion of longitudinal room after subtracting both
   hull radii. This diagnostic assumes continued observed velocity. It cannot
   certify future separation. Require the existing four-branch following
   forecast and preferred P5 reserve separately.
2. If following fails, require a nonzero heading offset to start lateral
   tracking. Stay with rolling tracking after the switch to avoid resetting
   a turning ship to straight following. Subsequent guides may hold or steer
   back. Recompute the P5 ranking every cycle.
3. Reuse the 12 s IPOPT rudder and shaft tracker and the numeric tail to
   100 s. After exhausting nominal options retry up to three guides whose
   bank margins were at least -10 m, in rank order. Scale shaft references
   to 95% and 85% within bounds. These are experimental search settings.
   The first accepted scaled preview identifies when nominal search alone
   would have stopped. No scaled reference replaces the original reserve.
4. Require the worst expanded-domain gap to meet both the preferred and
   tracked P5 guides' original worst gaps. Apply the existing motion,
   static water, rule proxy and four traffic screens. Independently replay
   and monitor the next ten seconds at one-second intervals.

The additional hard acceptance check uses an infinite straight strip centered
on the reference line. Subtract peak absolute cross-track displacement, hull
bounding radius, position uncertainty and half a step at maximum ground speed
from half the channel width. Require a nonnegative remainder on every preview,
including retries. This conservative disk ignores orientation and the check
assumes the speed bound between samples. It covers own ship only. There is
no ENC bank geometry or bank term inside IPOPT. A failed search does not
prove that every continuous trajectory would be infeasible.

## Observations

Times in seconds, distances in meters. The nominal hybrid stops at the first
accepted scaled retry in the full run, confirmed by a separate replay without
retries. A dash means no lateral preview was accepted. The baseline uses no
strip check and stays on the centerline. XTE covers only committed motion.

| Initial gap | Peer | Width | Follow end | First lateral | Nominal end | Hybrid end | Peak XTE |
|---:|---|---:|---:|---:|---:|---:|---:|
| 140 | steady | 200 | 0 | — | 0 | 0 | 0 |
| 300 | steady | 140 | 70 | — | 70 | 70 | 0 |
| 300 | steady | 200 | 70 | 70 | 100 | 110 | 10.67 |
| 300 | steady | 300 | 70 | 70 | 110 | 150 | 43.60 |
| 400 | steady | 200 | 240 | — | 240 | 240 | 0 |
| 400 | slows | 140 | 110 | — | 40 | 40 | 0 |
| 400 | slows | 200 | 110 | 40 | 70 | 90 | 10.99 |
| 400 | slows | 300 | 110 | 40 | 160 | 200 | 38.95 |
| 500 | slows | 200 | 240 | 40 | 120 | 150 | 8.15 |

Eight hybrid runs halt for review. Only the steady 400 m case uses the full
budget and it still closes on the peer. All retain responsibility. No run
completes an overtake. Switching on the first observed speed loss can cut
short an otherwise admissible following prefix, especially in a narrow strip.
The minimum remaining predicted bank allowance in the 500 m case was only
0.033 m after buffers. This sensitivity warrants explicit uncertainty tests.
The next comparison should keep verified temporary slowing available during
lateral preparation and put strip bounds inside trajectory optimization.
