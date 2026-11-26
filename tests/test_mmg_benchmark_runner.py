import math

from scripts.run_mmg_comparison import (
    experiment_run_tag,
    make_zigzag_schedule,
    simulate_schedule,
)
from shipnav.schemas.navigation import ShipState


class FakeHeadingAdapter:
    def step(self, state, rudder_angle_rad, propeller_rps, time_step_s):
        heading = (
            state.heading_rad + 2.0 * rudder_angle_rad * time_step_s
        ) % (2.0 * math.pi)
        surge = state.surge_mps
        x = state.x_m + surge * math.cos(state.heading_rad) * time_step_s
        y = state.y_m + surge * math.sin(state.heading_rad) * time_step_s
        return ShipState(
            x_m=x,
            y_m=y,
            heading_rad=heading,
            surge_mps=surge,
            sway_mps=0.0,
            yaw_rate_radps=2.0 * rudder_angle_rad,
        )


def initial_state():
    return ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=5.0,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )


def test_zigzag_schedule_switches_on_heading_threshold():
    adapter = FakeHeadingAdapter()
    controls, switches, rows = make_zigzag_schedule(
        adapter,
        initial_state(),
        propeller_rps=1.0,
        dt_s=1.0,
        steps=8,
        rudder_amplitude_rad=math.radians(10.0),
        heading_amplitude_rad=math.radians(10.0),
    )
    assert len(controls) == 8
    assert len(rows) == 9
    assert len(switches) >= 2
    assert switches[0]["target_heading_change_rad"] == math.radians(10.0)
    assert switches[0]["new_direction"] == -1
    assert switches[1]["target_heading_change_rad"] == -math.radians(10.0)
    assert switches[1]["new_direction"] == 1


def test_simulate_schedule_records_state_at_each_step():
    adapter = FakeHeadingAdapter()
    controls = [math.radians(5.0), -math.radians(5.0), 0.0]
    rows = simulate_schedule(adapter, initial_state(), controls, 1.0, 0.5)
    assert len(rows) == 4
    assert rows[0]["time_s"] == 0.0
    assert rows[-1]["time_s"] == 1.5
    assert rows[-1]["rudder_angle_rad"] == 0.0



def test_experiment_run_tag_is_deterministic_and_changes_with_trial_inputs():
    base = {
        "initial_speed_mps": 7.5,
        "propeller_rps": 0.85,
        "rudder_x_over_lpp": -0.5,
        "time_step_s": 0.5,
        "duration_s": {"straight": 120.0, "turning": 600.0, "zigzag": 800.0},
        "turn_rudder_deg": 35.0,
        "zigzag_rudder_deg": 10.0,
        "zigzag_heading_deg": 10.0,
    }
    first = experiment_run_tag("KVLCC2_FULL", base)
    assert experiment_run_tag("KVLCC2_FULL", base) == first

    changed_rudder = {**base, "turn_rudder_deg": 30.0}
    changed_duration = {
        **base,
        "duration_s": {**base["duration_s"], "turning": 500.0},
    }
    assert experiment_run_tag("KVLCC2_FULL", changed_rudder) != first
    assert experiment_run_tag("KVLCC2_FULL", changed_duration) != first
    changed_runtime = {
        **base,
        "runtime_fingerprint": {"shipmmg_version": "0.0.12"},
    }
    assert experiment_run_tag("KVLCC2_FULL", changed_runtime) != first



class RecordingAdapter:
    def __init__(self):
        self.rudder_samples = []

    def step(self, state, rudder_angle_rad, propeller_rps, time_step_s):
        self.rudder_samples.append((rudder_angle_rad, time_step_s))
        return ShipState(
            x_m=state.x_m + state.surge_mps * time_step_s,
            y_m=state.y_m,
            heading_rad=state.heading_rad,
            surge_mps=state.surge_mps,
            sway_mps=0.0,
            yaw_rate_radps=0.0,
        )


def test_simulate_schedule_applies_finite_rudder_rate_with_substeps():
    adapter = RecordingAdapter()
    rows = simulate_schedule(
        adapter,
        initial_state(),
        [math.radians(10.0), -math.radians(10.0)],
        propeller_rps=1.0,
        dt_s=1.0,
        rudder_rate_radps=math.radians(10.0),
        rudder_substep_s=0.1,
    )
    assert len(adapter.rudder_samples) == 20
    assert adapter.rudder_samples[0][0] == math.radians(1.0)
    assert adapter.rudder_samples[9][0] == math.radians(10.0)
    assert adapter.rudder_samples[10][0] == math.radians(9.0)
    assert abs(adapter.rudder_samples[19][0]) < 1e-12
    assert rows[1]["rudder_angle_rad"] == math.radians(10.0)
    assert abs(rows[2]["rudder_angle_rad"]) < 1e-12


def test_simulate_schedule_keeps_instantaneous_actuator_when_rate_is_omitted():
    adapter = RecordingAdapter()
    rows = simulate_schedule(
        adapter,
        initial_state(),
        [math.radians(10.0)],
        propeller_rps=1.0,
        dt_s=1.0,
    )
    assert len(adapter.rudder_samples) == 1
    assert adapter.rudder_samples[0] == (math.radians(10.0), 1.0)
    assert rows[-1]["rudder_angle_rad"] == math.radians(10.0)


def test_zigzag_schedule_uses_rate_limited_rudder_for_threshold_detection():
    adapter = FakeHeadingAdapter()
    controls, switches, rows = make_zigzag_schedule(
        adapter,
        initial_state(),
        propeller_rps=1.0,
        dt_s=1.0,
        steps=8,
        rudder_amplitude_rad=math.radians(10.0),
        heading_amplitude_rad=math.radians(10.0),
        rudder_rate_radps=math.radians(10.0),
        rudder_substep_s=0.1,
    )
    assert len(controls) == 8
    assert rows[1]["rudder_angle_rad"] == math.radians(10.0)
    assert len(switches) >= 1
