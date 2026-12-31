# P5.10 parameterized single-screw cargo dynamics

Start from [the JSON example](../data/experiments/p510_cargo.json). Set the
vessel ID, loading ID, source and full geometry including both Lpp and LOA.
Use displacement mass in kg. Deadweight and cargo capacity cannot substitute
for displacement. Provide propeller diameter, blade count, pitch and expanded
area ratios, rudder dimensions and limits, and the requested speed in m/s.

    python -m scripts.run_p510_cargo --design data/experiments/p510_cargo.json --json-out results/custom.json
    python -m scripts.run_p510_cargo --json-out results/p510_cargo.json

For Python use CargoDesign.model_validate_json and pass the design to
prepare_cargo_profile as design_basis. Existing Path inputs retain their
previous behaviour. Select seawater for 1025 kg/m³ and freshwater for
1000 kg/m³. The builder checks the density, derives Cb from the loading,
recomputes the empirical prior, mass and yaw inertia, resistance and thrust
balance, and creates a fresh profile with matching navigation geometry.
The operating speed becomes an exact resistance grid point within 0.5–7 m/s.
The empirical domain and powering solver can reject further cases.
Use profile_fixture from scripts/run_p54_trajectory_benchmark.py for the
synthetic planner setup. Its domain policy and manoeuvring assumptions are
still fixtures. Each profile requires a unique profile ID when parameters vary.

For same-hull sensitivity, CargoDesign.at_constant_cb takes a new loading_id,
displacement_mass_kg and water_density_kg_m3. It holds dimensions and hardware
fixed except for draft, computed as mass / (density × Lpp × B × Cb). Use a
separate explicit geometry with measured draft for real loading conditions.
Fixed Cb ignores trim and actual changes in submerged hull shape. Hardware
dimensions stay fixed across loading cases. Empirical interaction terms can
vary. The default procedure retains the existing propeller/rudder longitudinal
stations, viscosity, efficiency assumptions and empirical hull-form grid.

## Numerical comparison

The [scenario report](../results/p510_cargo.json) records all inputs, prior
case, inertial parameters and the 60 s MMG response. Each run starts at the
solved steady speed. One trajectory holds zero rudder. The other ramps to
15 degrees port subject to the declared rudder limits, holding the operating
shaft rate for 240 steps of 0.25 s. The CI runner checks surge residual below
0.01 N and straight speed drift below 1e-5 m/s. These tolerances check numerical
consistency only. The underlying MMG step accepts actual rudder angle directly.

The 800 and 1250 tonne designs also change geometry and hardware. They cannot
isolate a mass effect. The 900 tonne case holds the reference hardware fixed
while changing displacement and draft. The fresh-water case retains the same
mass. The speed case retains the same hull and hardware. All six use the same
seed and sample index. The public empirical prior, synthetic dimensions and
single fixed-pitch propeller assumptions require independent validation before
making vessel-specific claims. Engine limits, propeller immersion, bank effects
and full shallow-water manoeuvring are outside this comparison.
