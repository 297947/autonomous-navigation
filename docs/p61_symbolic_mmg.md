# P6.1–2 | Parameterized CasADi MMG and parity experiment

Use Python 3.11 and the existing optional dependency.

    python -m pip install -e ".[dev,mpc-casadi]"
    python -m pytest -q tests/test_p61_symbolic.py
    python -m scripts.run_p62_mmg --json-out results/p62_mmg.json

[Recorded report](../results/p62_mmg.json). The reference is the same
MMGSingleScrewSingleRudderModel that the P5 planner creates for SingleScrewSpec.
Other backends are unsupported. No P5 execution or safety logic changes.

    model = create_dynamics_model(profile)
    graph = build_symbolic_mmg(model)
    p = graph.parameters(model)
    dx, loads, margins = graph.rhs(x, control, p)
    A, B = graph.jacobian(x, control, p)
    xf, stage_margins = graph.step(x, control, p, dt)

State is east, north, CCW heading from east, surge, port sway at CG, CCW yaw
rate. Inputs are actual port rudder radians and shaft rev/s. Units are SI.
Load columns are hull, propeller and rudder, rows X, Y and yaw moment.
The graph keeps heading continuous. Compare angles modulo 2π at the interface.
Reuse parameters(model) for another vessel. Rebuild for changed resistance
table length, KT polynomial order, lateral basis or wake family. KQ and
shaft power are outside the state ODE.

Raw functions are for optimization. Require finite values and nonnegative
margins, including dt and all four RK4 stages. Per-stage order is surge,
shaft rate, resultant speed, lower/upper resistance speed, lower/upper wake,
lower/upper advance ratio and mass determinant. Small positive floors represent
strict inequalities. Check the terminal state separately before continuing.
These are model validity conditions only. Actuator limits, navigable water,
traffic and independent safety replay remain separate requirements.
Piecewise resistance uses the left interval at internal knots. Wake, rudder
inflow and clipped slipstream branches can also be nonsmooth.

## Experiment

Reuse the six P5.10 scenarios and fixed prior seed 20261210. Two graphs
suffice because the 4.25 m/s design adds a resistance knot. For each design
cross surge 2.31, 4.17, 5.33 m/s with (sway, yaw rate) pairs (-0.18, 0.003),
(0, 0), (0.18, -0.003), rudder -15, 0, 15 degrees and nominal shaft factors
0.85, 1, 1.15. These instantaneous probes do not prescribe actuator steps.
Compare component loads, six derivatives and 0.25 s RK4 steps at all 486
points. Check A and B against centered differences of the numeric backend
(step 1e-6) at 324 off-axis points away from switches. Run port and starboard
rate-limited 60 s turns for each profile, checking every 0.25 s sample.
The report gives absolute component maxima in the corresponding SI units.
Any domain failure, nonfinite error or tolerance violation aborts the run.

This tests implementation agreement on synthetic cases. It does not calibrate
the ship, demonstrate avoidance or establish differentiability at switches.

## P6.3 initial IPOPT tracking experiment

    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p63_tracking > results/p63_tracking.json

[Sample histories](../results/p63_tracking.json). The P5.10 reference and
large hulls start parallel to an infinite eastbound line at +5 and -5 m
respectively. The baseline at nominal shaft speed and zero rudder has zero
sway/yaw and keeps its offset. Use the P5.4 profile fixture's limits. Optimize
12 one-second pairs of actual rudder and shaft speed by single shooting.
Replay all 12 with the numeric MMG, reject invalid transitions, then advance
only the first second. Repeat 20 times. The previous shifted sequence only
initializes IPOPT. A failure ends that case and the script returns nonzero.

The exploratory objective penalizes cross-track error, periodic heading
error, speed error, rudder effort, actuator changes and departure from
equilibrium shaft rate. Terminal tracking weight is four. All weights are
illustrative. The initial cold-start formulation without shaft departure
cost exhausted 100 iterations at solve 4 on the large hull. Shifted starts
alone also failed, and adaptive barrier updates with shifted starts failed
at solve 5. Adding 2*(n/n_nominal - 1)^2 with shifted starts and the default
barrier strategy completed both local runs without changing constraints.
This is a tuning observation on these same cases, not a robustness test.
Both trajectories initially move slightly farther from the line and remain
offset at 20 s. No obstacle, encounter, finite route, chart, continuous servo,
fallback or timing guarantee is represented. Never dispatch these previews
to a vessel or substitute this motion replay for P5 safety screening.

### Extended run and open convergence issue

[60 s local results](../results/p63_tracking_60s.json), Python 3.12 and CasADi
3.7.2, one OpenBLAS thread. Reproduce with the same run function.

    from scripts.run_p63_tracking import run
    cases = [run(cycles=60), run("large", -5., cycles=60)]

The reference stopped before applying sample 42 (IPOPT iteration limit).
Replaying the first 41 recorded samples and resetting the initial guess to
the current actuators reproduced the limit. The last unsuccessful cold-start
iterate was inspected for diagnosis only. At the 12 predicted endpoints,
midship speed was about 0.00010–0.00035 m/s below the 4.5 m/s drag knot.
Rudder beta changed from -0.000736 to +0.000737 rad between predicted
seconds 7 and 8, crossing the gamma switch (0.306 to 0.605). This does not
identify the cause. Check intermediate RK stages and directional derivatives
before changing the optimizer. Keep the exact numeric model for replay.
The large hull finished 60 samples with a final signed offset of +0.069 m.
Do not count the interrupted run as a completed tracking experiment.

### P6.3 convergence follow-up

    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p63_convergence > results/p63_convergence.json

[Paired results and restart diagnostics](../results/p63_convergence.json).
Keep the previous reports as the unmodified baseline. Pass
`rudder_blend_rad=0.0` to the tracking experiment to reproduce that formulation.
The default symbolic MMG remains exact. Only TrackingExperiment opts into
a C2 transition in the rudder inflow coefficient. With half-width w = 0.001
rad, clamp t = (beta_R / w + 1) / 2 to [0, 1] and interpolate from gamma
minus to gamma plus with weight t³(10 − 15t + 6t²). This preserves zero lateral
inflow at zero beta_R and both outer branches. The width is an experimental
choice, not a calibrated physical parameter. Drag interpolation is unchanged.

The script reconstructs the cycle 42 initial state from the archived numeric
history. The last rejected cold-start iterate had opposite signs at RK4
stages 2 and 3 in prediction step 8. All 48 stage speeds were below the
4.5 m/s knot. Changing only the rudder transition made all four nonzero
widths converge in 11 iterations in this probe. This supports sensitivity to
the switch without establishing a unique cause for every failure.

The paired experiment holds offsets, solver tolerances, iteration budget,
weights, limits and independent numeric replay fixed. Exact runs stopped
before cycles 42 and 14 for reference and light respectively. The blended
runs finished 60 cycles each across all six designs. The worst Euclidean
position difference between optimizer and exact replay over the 12 predicted
samples per solve was below 0.000046 m. This measures model discrepancy for
the same controls, not route error or real-world precision. Only the first
exact replay sample advances the simulation. Failed solves never advance it.
Six synthetic straight-line cases cannot establish general convergence.
