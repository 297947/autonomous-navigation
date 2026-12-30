"""Straight ENU channel for one-second MMG tracking experiments."""

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, sin

from shipnav.schemas.vessel import HullEnvelope

# Extra optimizer-only margin for symbolic versus numeric replay (meters).
SOLVE_BUFFER_M = 0.01


@dataclass(frozen=True)
class Channel:
    start: tuple[float, float]
    heading: float
    width_m: float
    hull: HullEnvelope
    position_error_m: float
    heading_error_rad: float
    speed_bound_mps: float

    @classmethod
    def from_setup(cls, a, width):
        if len(a.route.points_m) != 2 or a.rollout_config.step_s != 1:
            raise ValueError("requires a straight leg and one-second grid")
        (x, y), (u, v) = a.route.points_m
        if not 0 < hypot(u - x, v - y) < float("inf"):
            raise ValueError("invalid channel axis")
        return cls(
            (x, y),
            atan2(v - y, u - x),
            width,
            a.domain.hull,
            a.rollout_config.position_error_bound_m,
            a.rollout_config.heading_error_bound_rad,
            a.limits.ground_speed_max_mps,
        )

    def __post_init__(self):
        if (
            len(self.start) != 2
            or not all(
                map(
                    isfinite,
                    (
                        *self.start,
                        self.heading,
                        self.width_m,
                        self.position_error_m,
                        self.heading_error_rad,
                        self.speed_bound_mps,
                    ),
                )
            )
            or self.position_error_m < 0
            or self.heading_error_rad < 0
            or self.speed_bound_mps <= 0
            or min(self.disk_limit, self.corner_limit) <= SOLVE_BUFFER_M
        ):
            raise ValueError("invalid or too narrow channel")

    @property
    def disk_limit(self):
        return (
            self.width_m / 2
            - self.position_error_m
            - self.speed_bound_mps / 2
            - self.hull.bounding_radius_m
        )

    @property
    def corner_limit(self):
        # Bound corner displacement due to angular uncertainty by arc length.
        offset = self.hull.reference_offset_bound_m
        radius = self.hull.bounding_radius_m - offset
        return (
            self.width_m / 2
            - self.position_error_m
            - self.speed_bound_mps / 2
            - offset
            - radius * self.heading_error_rad
        )

    def cross(self, x, y):
        return (y - self.start[1]) * cos(self.heading) - (x - self.start[0]) * sin(self.heading)

    def constrain(self, opti, x, ca):
        cross = self.cross(x[0], x[1])
        disk = self.disk_limit - SOLVE_BUFFER_M
        bound = self.corner_limit - SOLVE_BUFFER_M
        opti.subject_to(opti.bounded(-disk, cross, disk))
        angle = x[2] - self.heading
        fore = self.hull.length_overall_m / 2 * ca.sin(angle)
        side = self.hull.maximum_beam_m / 2 * ca.cos(angle)
        for i in (-1, 1):
            for j in (-1, 1):
                corner = cross + i * fore + j * side
                opti.subject_to(opti.bounded(-bound, corner, bound))

    def margin(self, state):
        """Numeric support of the rectangle, independent of symbolic corners."""
        angle = state.heading_rad - self.heading
        span = (
            self.hull.length_overall_m * abs(sin(angle))
            + self.hull.maximum_beam_m * abs(cos(angle))
        ) / 2
        return min(self.disk_limit, self.corner_limit - span) - abs(
            self.cross(state.x_m, state.y_m)
        )
