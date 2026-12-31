"""Finite-window MMG turn probes for comparative research scenarios."""

from dataclasses import dataclass
from math import atan2, hypot, isfinite, radians

from shipnav.global_planner.route_tracking import wrap_angle_rad
from shipnav.local_planner.trajectory_planner import _ground
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.ship_model.vessel_profile import SingleScrewSpec, VesselProfile


@dataclass(frozen=True)
class TurnResponse:
    port_m: float
    starboard_m: float

    @property
    def larger_m(self) -> float:
        return max(self.port_m, self.starboard_m)


def probe_turn_response(profile: VesselProfile) -> TurnResponse:
    """Distance divided by net course change, including the initial rudder ramp."""
    speed, shaft = profile.nominal_speed_mps, profile.nominal_shaft_rate_rps
    limit, rate = profile.rudder_max_deg, profile.rudder_rate_deg_s
    if not isinstance(profile.backend, SingleScrewSpec) or None in (speed, shaft, limit, rate):
        raise ValueError("single-screw profile with nominal speed, RPM and rudder limits required")

    def probe(sign):
        model = create_dynamics_model(profile)
        state = ShipState(x_m=0, y_m=0, surge_mps=speed, heading_rad=0)
        distance = course = change = 0.0
        for i in range(1, 241):
            rudder = sign*radians(min(15, limit, rate*i*0.25))
            nxt = model.step(state, rudder, shaft, 0.25)
            vx, vy = _ground(nxt)
            if hypot(vx, vy) < 0.1:
                raise ValueError("course undefined in turn probe")
            angle = atan2(vy, vx)
            change += wrap_angle_rad(angle-course)
            distance += hypot(nxt.x_m-state.x_m, nxt.y_m-state.y_m)
            course, state = angle, nxt
        if not isfinite(change) or not isfinite(distance) or sign*change <= 1e-6:
            raise ValueError("unresolved turn response")
        return distance/abs(change)

    return TurnResponse(probe(1), probe(-1))
