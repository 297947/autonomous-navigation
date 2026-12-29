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
