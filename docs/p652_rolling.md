# P6.5 | Rolling overtaking experiment

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p652_rolling.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p652_rolling > results/p652_rolling.json

[Recorded experiment](../results/p652_rolling.json) using the existing
CasADi extra. The baseline is archived in results/p514_overtaking.json.
The mixed fleet uses the small 800 t design and the large 1250 t peer.
Each forecast starts from the current observation. No future truth enters
the controller. This is a synthetic simulation with a single contact.

## Control and replay

Reuse the P5.14 planner, encounter memory, 100 s CV and three maneuver
branches, synthetic release evidence and independent truth monitor.
Use a 12 s IPOPT tracker to follow the ranked guide, with penalties on
actual rudder and shaft deviations. Complete the forecast from that
preview's final state using guide actuators plus heading feedback.
Check the entire 100 s numeric trajectory for motion, static water, rule
proxies and expanded domains on all four branches. Try another ranked
guide on failure. Never execute the tail. Independently integrate each
one-second step of the first ten seconds and recheck the actuator and
ship state before applying the existing truth and continuation monitors.
A new observation triggers a new plan at the next ten-second boundary.
This implementation uses P5 upper guidance, not a fresh 100 s IPOPT
optimization at each cycle. The earlier single-snapshot optimizer is unchanged.

The P6.4 held-command model limits the initial command gap to rate times
time constant. Its actual rate then decays immediately. In the optional
saturated model the derivative is the command error divided by the time
constant, clipped to the same rate limits. Integration is linear at the
limit, then exponential after the gap falls to rate times time constant.
The bounded actuator values feed each RK4 stage. We retained 2 s and 4 s
synthetic time constants. Guide initialization and a small command penalty
addressed iteration limits on the initial saturated trials. Neither actuator
model has been calibrated against measured steering gear.

## Reading the results

- strict_initial keeps the additional P6.5 per-guide worst-gap comparison.
  At 140 m all four choices fail either that comparison or a traffic gate.
  This is the default rolling behavior, with no execution at time zero.
- original_lag_initial uses the P6.4 actuator model and P5.14 screens.
  Every candidate has potential conflict in the slowing branch.
- matched_p514_screen is an explicit comparison arm using saturated response
  and the same P5.14 gates as the archived baseline. It omits the extra P6.5
  comparison against the candidate's own surplus clearance. Never classify
  these runs as strict passes. The smallest predicted expanded gap reaches
  only 0.133 m. This proxy is distinct from the simulated circular hull gap.
- sensitivity_160m changes the initial separation and uses the original
  lag response. Smaller deviation accompanies smaller hull clearance.
  Do not attribute this difference to separation alone.

The 5 degree turn completes under matched screens, while the 20 degree
turn triggers the original monitor before committing the 35 s sample.
A halt is not recovery. Neither nominal tracking improvement nor operational
safety is established. No real-time guarantees or inland-rule claims.
