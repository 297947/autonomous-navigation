# P6.5 | Single-contact offline traffic refinement

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p65_traffic.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p65_traffic > results/p65_traffic.json

[Recorded snapshots](../results/p65_traffic.json). Use the existing CasADi
extra. These are single solves from time zero. They neither execute commands
nor demonstrate closed-loop passage or return to route.

Use the P5.10 reference cargo profile, P5.4 straight-leg synthetic contacts
and P5.14 action set and maneuver envelope. The hold candidate first shows
possible expanded-domain conflict at 71, 66 and 61 seconds for head-on,
crossing and overtaking. A 12-second tracker alone cannot see those conflicts.

1. Run P5 with the observed CV track. Keep only a ranked guide surviving
   all P5.14 alternatives. Gap order is CV, negative then positive 5-degree
   turn over 10 s, and a separate 20% speed reduction over 10 s. Each branch
   continues at its final velocity. The target has a synthetic 35 by 8 m hull.
2. Use IPOPT direct multiple shooting with 100 one-second intervals and
   P6.4 first-order actuators. Choose one fixed separation axis per segment
   per branch using the guide. Bound own domain at the maximum allowed
   speed including chord speed. Apply both rotated endpoint supports plus
   angular and position uncertainty against the target swept support.
   Smooth absolute values upwards. Require the worst P5 expanded gap as
   a common reserve plus 0.1 m solver buffer. This conservative restriction
   can reject other feasible passing sides. It does not preserve every
   individual branch gap.
3. Minimize cross-track, heading, speed, guide deviation and actuator costs.
   For these active head-on and crossing cases request an early starboard
   course change. Assess rules on the observed encounter and nominal path,
   not as new duties inferred from hypothetical future turns.
4. Replay all setpoints through the numeric MMG and check P5 motion, water,
   rule proxy and all four traffic screens. Reject missing evidence and any
   reduction in worst expanded gap. Gaps are axis separation bounds, not
   physical hull distances. Only diagnostics leave the experiment.

Initial development with sqrt(t² + 1e-10) and no guide-deviation penalty hit
100 iterations in head-on and overtaking. Using sqrt(t² + 1e-6) and guide
weight 0.5 converged, but without the extra P5 reserve the head-on worst
gap fell to 0.58 m. The final paired runs enforce the reserve. This choice
is an experimental comparison condition. Elapsed times include P5 search,
NLP construction, solve and replay. No real-time claim is supported.

P5 guide controls are sampled holds, whereas P6 uses actuator lag. Peak
deviation comparisons are end-to-end, not isolated optimizer effects.
The overtaking target starts at 230 m and moves at 2 m/s. It differs from
the P5.14 140 m mixed-fleet closed loop. At 100 s the optimized own ship
is only about five metres ahead longitudinally. No release is inferred.
