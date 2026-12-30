# P6.5.3 | Can early slowing avoid a lateral maneuver?

Use the same CasADi extra and mixed fleet as [rolling replay](p652_rolling.md).

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p653_following.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p653_following > results/p653_following.json

[Recorded runs and per-cycle forecasts](../results/p653_following.json)

## Scope and method

This optional reference controller isolates longitudinal authority on a straight
leg. It uses numeric MMG and the saturated actuator model without an IPOPT solve.
P5.14 and the default rolling controller are unchanged. The synthetic observer
labels the encounter as potential risk from the first fix, even at long range,
and supplies no clearance. This tests the effect of earlier intervention.
Automatic long-range detection remains untested. The controller sees current
observations only. The scripted slowdown at 35 s enters through subsequent fixes.

The small design starts at 4.5 m/s behind a large peer moving at 2.5 m/s.
Each 10 s cycle requires a ranked P5 plan. Use zero rudder and search between
minimum and current shaft speed by bisection for terminal surge at 100 s.
Saturate at minimum if necessary. This only reduces shaft demand. Reject a
predicted pass on any branch. Check motion, static water, the nominal rule
proxy and all four expanded-domain forecasts. The worst gap must meet the
preferred P5 candidate's worst gap. The guide ID in the trace identifies this
comparison only. Independently replay and monitor each committed second.

The separate open-water diagnostic solves zero surge acceleration at the
minimum allowed 1.431817 rps and gets 2.414 m/s. With actuator lag the first
one-second sample at or below 2.5 m/s occurs at 431 s after closing 211.38 m
on a constant-speed peer. This distance excludes all safety margins. A peer at
2.0 m/s remains slower than the equilibrium even at minimum shaft speed.
These numbers depend on the synthetic loading, resistance and forward-only
limits. They cannot establish real vessel stopping performance.

## Results

| Initial center spacing (m) | Peer | End (s) | Minimum executed hull gap bound (m) | Outcome |
|---:|---|---:|---:|---|
| 140 | steady | 0 | no execution | predicted pass |
| 300 | steady | 70 | 143.81 | forecast traffic veto |
| 400 | steady | 240 | 152.38 | cycle budget |
| 400 | slows 20% | 110 | 171.51 | preferred reserve veto |
| 500 | slows 20% | 240 | 149.88 | cycle budget |

At 110 s the proposed worst expanded gap was 5.96 m against a 6.66 m
reference. These forecast bounds differ from measured hull gaps on executed
prefixes. Both budget runs end at 2.729 m/s with positive closing speed.
All five retain duty. None demonstrates sustained following or completed
overtaking. Near-zero lateral error follows directly from straight initial
conditions and zero rudder. Comparing it with completed lateral passes would
misrepresent the task. The next comparison needs a feasible lateral option
when matching speed is impossible, with the same independent screens.
