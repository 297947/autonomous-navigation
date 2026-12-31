# P6.4 | Continuous actuators and timed ENU tracking

[Recorded cases](../results/p64_servo.json) build on the
[P6.3 convergence work](p61_symbolic_mmg.md). To reproduce with Python 3.11
and the existing dev and mpc-casadi extras, run

    python -m pytest -q tests/test_p64_servo.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p64_servo > results/p64_servo.json

## Contract

Pass a source-labelled ServoResponse to TrackingExperiment. The previous
rudder angle and shaft rate are the two additional actual states. The solver
selects setpoints held for one second. For each actuator, time t within the
hold gives a(t) = a(0) + (command − a(0)) (1 − exp(−t / tau)).
The magnitude of the derivative peaks at zero. Limit the command gap to
tau times the profile's rate limit and bound both initial value and command.
Monotonicity keeps actual values inside their bounds. RK4 uses the analytic
response at t = 0, 0.5, 0.5, 1. This is a first-order approximation without
dead time, engine torque dynamics or acceleration limits.

The optimizer retains the P6.3 rudder blend. Numeric replay evaluates the
original MMG derivative at each stage and checks speed, sway, yaw and model
domain before accepting the preview. Ship-state constraints are sampled,
not continuous-time guarantees. The returned preview contains actual
actuators. The commands property records setpoints for analysis. Advance only
the first replayed sample. Omitting response retains the P6.3 hold model.

With timed_route enabled, pass one finite (east m, north m, CCW heading rad)
row for each future second. The cross-track metric is signed displacement
normal to the scheduled tangent. Along-track error also enters the objective.
This is different from shortest distance to the entire path. The benchmark
starts on the line at nominal speed and follows the prescribed geometry for
60 seconds. It continues the final curvature through the lookahead. Circular
arcs have radius 450 m. S changes curvature at 30 s, alternating bends at
20 and 40 s. These references have abrupt curvature changes.

## Interpretation

The 2 s rudder and 4 s shaft time constants are synthetic, shared across
profiles pending measured responses. P5.4 supplies the research limits.
The 12 s reference S case reached 5.66 m peak absolute normal error with
lag and 4.37 m with the P6.3 sampled actuator model. Both use the same
timed objective. This compares two modeled plants, not two controllers
operating the same plant. For sampled actuators, rate fields are one-second
increments divided by the interval. For first-order dynamics they are
analytic peak rates. The steady straight case starts with zero offset.

The three reference S horizon cases were timed sequentially locally.
Other cases ran concurrently and are unsuitable for latency comparisons.
Elapsed time includes formulation initialization on the first solve,
IPOPT and full numeric replay, excluding object construction. Machine load
and solver versions affect these figures. No real-time deadline, chart,
traffic or collision safety is demonstrated. Runs abort on invalid replay
or solver failure and retain the failure cycle.
