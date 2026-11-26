import math

from shipnav.schemas.navigation import ShipState
from scripts.run_mmg_comparison import make_zigzag_schedule, simulate_schedule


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
