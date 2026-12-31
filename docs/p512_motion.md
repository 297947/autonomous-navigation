# P5.12 — Motion hypotheses and shadow traffic screening

Run `python -m scripts.run_p512_motion --json-out results/p512_motion.json`.
No change to P5.11 execution, its 100 s horizon, or its two initial halts.

## Reuse and adaptation

Reuse P5.1 TargetTracker CV and CTRV and P5.3 dynamic domains. Implement the
discounted model-weight update from [Raftery, Kárný & Ettler, 2010](https://sites.stat.washington.edu/raftery/Research/PDF/Karny2010.pdf).
This is a two-model adaptation of DMA. No state mixing or Kalman covariance
is implied. Each observer has its own bank. Each accepted report scores the
previous forecasts at its timestamp before updating the bank. The log odds
of CTRV are 0.8 times old log odds plus CV loss minus CTRV loss. The Gaussian
position loss is half the squared radial error in units of 1 m, capped at
50. Clip log odds to ±8 and discount once for the next prediction. These
are synthetic tuning assumptions. Fallback to CV alone if turn history
is insufficient. Weights describe motion fit, not willingness to yield.

For scoring, compare sustained turn with a turn lasting one observation
interval (10 s) followed by constant tangent velocity. This prevents
indefinite extrapolation of the last observed course change. It can
underpredict persistent turns. Neither mean path is used for clearance.
Screen the raw CV and CTRV paths separately against B's hold rollout,
retaining the measured heading assumption and 12 m / 12 degree bounds.
These bounds are unvalidated for future turns. Conflict in either branch
for any peer vetoes nominal clear. Missing branches are unknown.

## Counterfactual trials

A follows either its P5.11 initial MMG proposal or hold. B holds in both
cases. These are hypothetical trajectories including blocked candidates.
Only samples up through each epoch reach the predictor. Score seven
overlapping epochs from 0 to 60 s per trajectory, every 10 s, using perfect
synthetic observations. Mean Euclidean endpoint errors (m) on proposals:

| Encounter | Lead (s) | CV | CTRV with CV fallback | DMA | Finite turn DMA |
|---|---:|---:|---:|---:|---:|
| Crossing | 10 | 1.42 | 0.78 | 0.88 | 0.88 |
| Crossing | 40 | 20.29 | 19.47 | 20.49 | 16.78 |
| Overtaking | 10 | 2.30 | 1.28 | 1.41 | 1.41 |
| Overtaking | 40 | 33.62 | 34.22 | 35.38 | 27.43 |

Hold errors are below 1e-8 m. The 40 s shadow window fits the remaining
100 s rollout at every epoch. Its flags cannot replace the original 100 s
decision. At 20 s in overtaking, CTRV clears and CV vetoes. No cooperative
agreement, legal intent, or mission success is inferred. The 10 s duration
was selected after inspecting these fixtures. Validate on independent
turns, reversals, noise and delayed reports before considering integration.
