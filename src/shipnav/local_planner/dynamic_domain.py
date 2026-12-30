"""P5.3 research-only asymmetric domains and conditional swept-envelope screening.

No domain is a legally prescribed passing distance or a proof of safe navigation.
Bounds are for explicit piecewise-linear centre/shortest-arc heading scenarios,
not actual unobserved vessel motion between prediction samples.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, pi, sin, sqrt

import numpy as np

from shipnav.local_planner.target_tracking import TrackPrediction
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.schemas.navigation import ShipState
from shipnav.schemas.vessel import HullEnvelope, VesselGeometry
from shipnav.ship_model.vessel_profile import VesselProfile

Pair = tuple[float, float]
Covariance2 = tuple[Pair, Pair]


def _pair(values: Sequence[float]) -> Pair:
    if len(values) != 2 or not all(isfinite(x) for x in values):
        raise ValueError("finite ENU pair required")
    return float(values[0]), float(values[1])


def _dot(a: Pair, b: Pair) -> float:
    return a[0]*b[0] + a[1]*b[1]


def _sub(a: Pair, b: Pair) -> Pair:
    return a[0]-b[0], a[1]-b[1]


def _neg(a: Pair) -> Pair:
    return -a[0], -a[1]


def _unit(a: Pair) -> Pair | None:
    n = hypot(*a)
    return (a[0]/n, a[1]/n) if isfinite(n) and n > 1e-12 else None


def _axes(heading: float) -> tuple[Pair, Pair]:
    return (cos(heading), sin(heading)), (-sin(heading), cos(heading))


def _angle_delta(a: float, b: float) -> float:
    return abs(atan2(sin(b-a), cos(b-a)))


@dataclass(frozen=True)
class ManoeuvringScenario:
    """Source-labelled conditional inputs, not guaranteed stopping/turn limits.

    Ground-speed deceleration is a scenario proxy, not derived automatically
    from mass, LOA, shallow-water resistance or through-water surge.
    """

    profile_id: str
    loading_id: str
    condition_id: str
    source_reference: str
    evidence_basis: str
    max_ground_speed_mps: float
    scenario_braking_deceleration_mps2: float
    scenario_turn_radius_m: float

    def __post_init__(self) -> None:
        if not all(s.strip() for s in (
            self.profile_id, self.loading_id, self.condition_id, self.source_reference
        )):
            raise ValueError("explicit profile/loading/condition/source required")
        if self.evidence_basis not in ("synthetic_test", "conditional_simulation", "documented"):
            raise ValueError("unsupported manoeuvring evidence basis")
        if not all(isfinite(x) and x > 0 for x in (
            self.max_ground_speed_mps, self.scenario_braking_deceleration_mps2,
            self.scenario_turn_radius_m,
        )):
            raise ValueError("positive finite speed/deceleration/turn-radius scenario required")


@dataclass(frozen=True)
class DomainPolicy:
    """Explicit non-calibrated sizing coefficients; all margins are nonnegative."""

    fore_length_factor: float
    aft_length_factor: float
    port_beam_factor: float
    starboard_beam_factor: float
    response_time_s: float
    turn_radius_factor: float

    def __post_init__(self) -> None:
        if not all(isfinite(x) and x >= 0 for x in self.__dict__.values()):
            raise ValueError("finite nonnegative domain coefficients required")


@dataclass(frozen=True)
class BodyExtents:
    """Four positive distances from the declared rectangular reference centre."""

    fore_m: float
    aft_m: float
    port_m: float
    starboard_m: float

    def __post_init__(self) -> None:
        if not all(isfinite(x) and x > 0 for x in self.__dict__.values()):
            raise ValueError("finite positive body extents required")

    @classmethod
    def hull(cls, hull: HullEnvelope) -> BodyExtents:
        return cls(hull.length_overall_m/2, hull.length_overall_m/2,
                   hull.maximum_beam_m/2, hull.maximum_beam_m/2)

    @property
    def radius_m(self) -> float:
        return hypot(max(self.fore_m, self.aft_m), max(self.port_m, self.starboard_m))

    def support_m(self, axis: Pair, heading_rad: float) -> float:
        forward, port = _axes(heading_rad)
        x, y = _dot(axis, forward), _dot(axis, port)
        return max(self.fore_m*x, -self.aft_m*x) + max(
            self.port_m*y, -self.starboard_m*y
        )


@dataclass(frozen=True)
class DynamicDomainProfile:
    profile_id: str
    geometry: VesselGeometry
    reference_offset_bound_m: float
    manoeuvre: ManoeuvringScenario
    policy: DomainPolicy

    def __post_init__(self) -> None:
        if (self.profile_id != self.manoeuvre.profile_id
                or self.geometry.loading_id != self.manoeuvre.loading_id):
            raise ValueError("manoeuvring scenario must match profile and loading")
        # Validate reference offset and complete LOA/max-beam envelope.
        self.hull

    @property
    def hull(self) -> HullEnvelope:
        return self.geometry.hull_envelope(reference_offset_bound_m=self.reference_offset_bound_m)

    @classmethod
    def from_vessel_profile(
        cls, profile: VesselProfile, *, reference_offset_bound_m: float,
        manoeuvre: ManoeuvringScenario, policy: DomainPolicy,
    ) -> DynamicDomainProfile:
        if profile.navigation_geometry is None:
            raise ValueError("explicit matching navigation geometry required; LOA is not Lpp")
        return cls(profile.profile_id, profile.navigation_geometry, reference_offset_bound_m,
                   manoeuvre, policy)

    def extents(self, ground_speed_mps: float, *, condition_id: str) -> BodyExtents:
        """Original rectangular research proxy, not a published/calibrated QSD."""
        m, p = self.manoeuvre, self.policy
        if condition_id != m.condition_id:
            raise ValueError("manoeuvring scenario condition mismatch")
        if not isfinite(ground_speed_mps) or not 0 <= ground_speed_mps <= m.max_ground_speed_mps:
            raise ValueError("speed outside explicit manoeuvring scenario")
        h = BodyExtents.hull(self.hull)
        length, beam = self.hull.length_overall_m, self.hull.maximum_beam_m
        response = ground_speed_mps*p.response_time_s
        braking = ground_speed_mps**2/(2*m.scenario_braking_deceleration_mps2)
        turn = p.turn_radius_factor*m.scenario_turn_radius_m
        return BodyExtents(
            h.fore_m + p.fore_length_factor*length + response + braking,
            h.aft_m + p.aft_length_factor*length,
            h.port_m + p.port_beam_factor*beam + turn,
            h.starboard_m + p.starboard_beam_factor*beam + turn,
        )


def _covariance(value: Sequence[Sequence[float]]) -> Covariance2:
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (2, 2) or not np.isfinite(matrix).all():
        raise ValueError("finite 2x2 position covariance required")
    if not np.allclose(matrix, matrix.T, rtol=1e-9, atol=1e-10):
        raise ValueError("symmetric position covariance required")
    matrix = (matrix+matrix.T)/2
    eig = np.linalg.eigvalsh(matrix)
    if eig[0] < -1e-9*max(1.0, float(abs(eig[-1]))):
        raise ValueError("positive semidefinite position covariance required")
    return (_pair(matrix[0]), _pair(matrix[1]))


@dataclass(frozen=True)
class DomainState:
    time_s: float
    position_m: Pair
    ground_velocity_mps: Pair
    heading_rad: float | None
    position_covariance_enu: Covariance2 | None = None
    position_error_bound_m: float | None = None
    heading_error_bound_rad: float | None = None

    def __post_init__(self) -> None:
        if not isfinite(self.time_s):
            raise ValueError("finite timestamp required")
        object.__setattr__(self, "position_m", _pair(self.position_m))
        object.__setattr__(self, "ground_velocity_mps", _pair(self.ground_velocity_mps))
        if self.heading_rad is not None:
            if not isfinite(self.heading_rad):
                raise ValueError("finite heading or explicit unknown required")
            object.__setattr__(self, "heading_rad", self.heading_rad % (2*pi))
        if self.position_covariance_enu is not None:
            object.__setattr__(self, "position_covariance_enu",
                               _covariance(self.position_covariance_enu))
        if self.position_error_bound_m is not None and (
            not isfinite(self.position_error_bound_m) or self.position_error_bound_m < 0
        ):
            raise ValueError("position-error scenario bound must be finite/nonnegative")
        if self.heading_error_bound_rad is not None and (
            not isfinite(self.heading_error_bound_rad)
            or not 0 <= self.heading_error_bound_rad <= pi
        ):
            raise ValueError("heading-error scenario bound must be in [0, pi]")

    @classmethod
    def from_ship_state(
        cls, state: ShipState, *, time_s: float, ground_velocity_mps: Pair,
        position_covariance_enu: Covariance2 | None = None,
        position_error_bound_m: float | None = None,
        heading_error_bound_rad: float | None = None,
    ) -> DomainState:
        """Use MMG pose but require explicit ENU ground velocity from caller."""
        return cls(time_s, (state.x_m, state.y_m), ground_velocity_mps, state.heading_rad,
                   position_covariance_enu, position_error_bound_m, heading_error_bound_rad)

    def position_padding_m(self, covariance_scale: float) -> float | None:
        """Require an explicit residual bound; never make missing model error zero.

        Without covariance the supplied bound must cover all position error.
        With covariance the bound must cover the residual/unmodelled errors.
        No independence assumption or collision probability is used.
        """
        if self.position_error_bound_m is None:
            return None
        if self.position_covariance_enu is None:
            return self.position_error_bound_m
        largest = max(0.0, float(np.linalg.eigvalsh(self.position_covariance_enu)[-1]))
        padding = self.position_error_bound_m + covariance_scale*sqrt(largest)
        return padding if isfinite(padding) else None


@dataclass(frozen=True)
class VesselPath:
    vessel_id: str
    observed_at_s: float | None
    hull: HullEnvelope | None
    states: tuple[DomainState, ...]
    profile_id: str | None = None
    source_status: str = "predicted"
    covariance_scope: str = "explicit_or_unavailable"

    def __post_init__(self) -> None:
        if not self.vessel_id.strip():
            raise ValueError("nonempty stable vessel ID required")
        object.__setattr__(self, "states", tuple(self.states))

    @classmethod
    def from_prediction(
        cls, prediction: TrackPrediction, *,
        headings_rad: Sequence[float | None] | None = None,
        heading_error_bounds_rad: Sequence[float | None] | None = None,
        position_error_bounds_m: Sequence[float | None] | None = None,
    ) -> VesselPath:
        """Consume P5.1 predictions; independent heading inputs align by point index.

        If supplied, heading/error sequences must be matched to the exact
        prediction grid and track ID by the caller. Do not substitute COG.
        Conditional turn-rate covariance does not bound unmodelled turn error.
        """
        count = len(prediction.points)
        for evidence in (headings_rad, heading_error_bounds_rad, position_error_bounds_m):
            if evidence is not None and len(evidence) != count:
                raise ValueError("independent pose/error evidence must align to prediction grid")
        states = []
        try:
            for i, point in enumerate(prediction.points):
                covariance = None
                if point.covariance_enu is not None:
                    matrix = np.asarray(point.covariance_enu, dtype=float)
                    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
                        raise ValueError("prediction covariance must be finite 4x4")
                    covariance = _covariance(matrix[:2, :2])
                states.append(DomainState(
                    point.time_s, point.position_m, point.ground_velocity_mps,
                    None if headings_rad is None else headings_rad[i],
                    covariance, None if position_error_bounds_m is None else
                    position_error_bounds_m[i],
                    None if heading_error_bounds_rad is None else heading_error_bounds_rad[i],
                ))
        except (ValueError, OverflowError, np.linalg.LinAlgError):
            return cls(prediction.target_id, prediction.observed_at_s, prediction.envelope, (),
                       source_status="invalid_prediction", covariance_scope="unavailable")
        return cls(prediction.target_id, prediction.observed_at_s, prediction.envelope,
                   tuple(states), source_status=prediction.status,
                   covariance_scope=prediction.covariance_scope)


@dataclass(frozen=True)
class DomainScreenConfig:
    horizon_s: float
    max_segment_s: float
    max_observation_age_s: float
    covariance_scale: float
    max_heading_change_rad: float
    separation_tolerance_m: float

    def __post_init__(self) -> None:
        if not all(isfinite(x) for x in self.__dict__.values()):
            raise ValueError("finite domain-screen settings required")
        if (min(self.horizon_s, self.max_segment_s, self.covariance_scale) <= 0
                or self.max_observation_age_s < 0 or self.separation_tolerance_m < 0
                or not 0 < self.max_heading_change_rad < pi):
            raise ValueError("invalid horizon, age, covariance, heading or tolerance")


@dataclass(frozen=True)
class LayerScreen:
    status: ScreenStatus
    reason: str
    minimum_axis_gap_bound_m: float | None = None
    first_possible_segment_start_s: float | None = None
    circular_fallback_segments: int = 0


@dataclass(frozen=True)
class DomainScreen:
    target_id: str
    hull: LayerScreen
    own_domain: LayerScreen
    expanded_own_domain: LayerScreen
    target_covariance_scope: str

    @property
    def status(self) -> ScreenStatus:
        values = (self.hull.status, self.own_domain.status, self.expanded_own_domain.status)
        if ScreenStatus.POTENTIAL_CONFLICT in values:
            return ScreenStatus.POTENTIAL_CONFLICT
        if ScreenStatus.UNKNOWN in values:
            return ScreenStatus.UNKNOWN
        return ScreenStatus.NO_NOMINAL_CONFLICT


def _unknown(reason: str) -> LayerScreen:
    return LayerScreen(ScreenStatus.UNKNOWN, reason)


def _path_error(path: VesselPath, now_s: float, config: DomainScreenConfig) -> str | None:
    if path.source_status != "predicted":
        return "unavailable_or_invalid_path"
    if path.hull is None:
        return "missing_hull_envelope"
    if (path.observed_at_s is None or not isfinite(path.observed_at_s)
            or not 0 <= now_s-path.observed_at_s <= config.max_observation_age_s):
        return "stale_or_future_path"
    times = tuple(s.time_s for s in path.states)
    if (len(times) < 2 or abs(times[0]-now_s) > 1e-6
            or abs(times[-1]-(now_s+config.horizon_s)) > 1e-6
            or any(not 0 < b-a <= config.max_segment_s+1e-6 for a, b in zip(times, times[1:]))):
        return "incomplete_or_invalid_path_coverage"
    return None


@dataclass(frozen=True)
class _SegmentBody:
    extents: BodyExtents
    start: DomainState
    end: DomainState
    padding_m: float
    angle_margin_rad: float | None

    @property
    def circumscribed(self) -> bool:
        return self.angle_margin_rad is None

    def support_m(self, axis: Pair) -> float:
        # Use a rectangle containing both endpoint shapes. Every nominal
        # orientation on the shortest arc is within half its arc of an endpoint.
        # A body rotation by delta moves any corner at most radius*abs(delta).
        radius = self.extents.radius_m
        if self.circumscribed:
            return radius + self.padding_m
        assert self.start.heading_rad is not None and self.end.heading_rad is not None
        assert self.angle_margin_rad is not None
        endpoint = max(self.extents.support_m(axis, self.start.heading_rad),
                       self.extents.support_m(axis, self.end.heading_rad))
        return min(radius, endpoint+radius*self.angle_margin_rad) + self.padding_m


def _segment_body(
    a: DomainState, b: DomainState, shape: BodyExtents, hull: HullEnvelope,
    config: DomainScreenConfig, *, expanded: bool,
) -> _SegmentBody | None:
    padding = hull.reference_offset_bound_m
    heading_error = 0.0
    if expanded:
        p, q = a.position_padding_m(config.covariance_scale), b.position_padding_m(
            config.covariance_scale
        )
        if p is None or q is None:
            return None
        padding += max(p, q)
        if a.heading_error_bound_rad is None or b.heading_error_bound_rad is None:
            heading_error = pi
        else:
            heading_error = max(a.heading_error_bound_rad, b.heading_error_bound_rad)
    margin = None
    if a.heading_rad is not None and b.heading_rad is not None and heading_error < pi:
        change = _angle_delta(a.heading_rad, b.heading_rad)
        if change <= config.max_heading_change_rad:
            margin = change/2 + heading_error
    return _SegmentBody(shape, a, b, padding, margin)


def _segment_gap(a: _SegmentBody, b: _SegmentBody) -> float:
    """Sufficient continuous separating-axis bound, not exact swept distance.

    Candidate axes include endpoint body axes and centre closest-chord axis.
    A positive gap on any fixed axis proves conditional separation during
    this whole chord. Nonpositive is possible intrusion, not proven overlap.
    """
    return max(gap for gap, _ in _segment_axis_gaps(a, b))


def _segment_directions(a: _SegmentBody, b: _SegmentBody) -> tuple[Pair, Pair, list[Pair]]:
    start = _sub(b.start.position_m, a.start.position_m)
    end = _sub(b.end.position_m, a.end.position_m)
    delta = _sub(end, start)
    norm_sq = _dot(delta, delta)
    if not isfinite(norm_sq):
        raise ValueError("invalid relative chord")
    closest = 0 if norm_sq == 0 else max(0.0, min(1.0, -_dot(start, delta)/norm_sq))
    closest_pair = (start[0]+closest*delta[0], start[1]+closest*delta[1])
    candidates = []
    for body in (a, b):
        for state in (body.start, body.end):
            if state.heading_rad is not None:
                candidates.extend(_axes(state.heading_rad))
    for pair in (start, end, closest_pair):
        unit = _unit(pair)
        if unit is not None:
            candidates.append(unit)
    # Only the coincident-centre/no-heading case has no intrinsic axis.
    if not candidates:
        candidates.append((1.0, 0.0))
    return start, end, candidates


def _segment_axis_gaps(a: _SegmentBody, b: _SegmentBody) -> list[tuple[float, Pair]]:
    """Expose the unchanged screen directions for offline replay diagnostics."""
    start, end, candidates = _segment_directions(a, b)
    gaps = []
    for direction in candidates:
        for axis in (direction, _neg(direction)):
            gap = (min(_dot(start, axis), _dot(end, axis))
                        - a.support_m(axis) - b.support_m(_neg(axis)))
            gaps.append((gap, axis))
    if not all(isfinite(x) for x, _ in gaps):
        raise ValueError("nonfinite separating-axis bound")
    return gaps


def _batch_gaps(left: list[_SegmentBody], right: list[_SegmentBody]) -> np.ndarray:
    """Same signed axes and arithmetic as _segment_gap, across complete chords."""
    starts, ends, directions = [], [], []
    for a, b in zip(left, right, strict=True):
        start, end, axes = _segment_directions(a, b)
        starts.append(start)
        ends.append(end)
        # Eight endpoint axes plus up to three nonzero centre directions.
        directions.append(axes + [axes[0]] * (11 - len(axes)))
    basis = np.asarray(directions, dtype=float)
    signed = np.concatenate((basis, -basis), axis=1)

    def dot(vectors, axes):
        return vectors[:, None, 0] * axes[:, :, 0] + vectors[:, None, 1] * axes[:, :, 1]

    def support(bodies, offset, axes):
        fore, aft, port, starboard, radius, margin, padding = np.asarray([
            (b.extents.fore_m, b.extents.aft_m, b.extents.port_m, b.extents.starboard_m,
             b.extents.radius_m, b.angle_margin_rad, b.padding_m) for b in bodies
        ], dtype=float).T[:, :, None]

        def endpoint(i):
            x = dot(basis[:, i], axes)
            y = dot(basis[:, i+1], axes)
            return np.maximum(fore*x, -aft*x) + np.maximum(port*y, -starboard*y)

        bound = np.maximum(endpoint(offset), endpoint(offset+2))
        return np.minimum(radius, bound + radius*margin) + padding

    with np.errstate(over="raise", invalid="raise"):
        centre = np.minimum(dot(np.asarray(starts), signed), dot(np.asarray(ends), signed))
        gaps = centre - support(left, 0, signed) - support(right, 4, -signed)
    if not np.isfinite(gaps).all():
        raise ValueError("nonfinite separating-axis bound")
    return gaps.max(axis=1)


def _screen_layer(
    own: VesselPath, target: VesselPath, own_segment_shapes: Sequence[BodyExtents],
    config: DomainScreenConfig, *, expanded: bool,
) -> LayerScreen:
    """Batch long rectangular layers only. Replay exceptional layers in full."""
    def scalar():
        return _scalar_screen_layer(own, target, own_segment_shapes, config, expanded=expanded)

    if len(own.states) < 9:
        return scalar()
    assert own.hull is not None and target.hull is not None
    target_shape = BodyExtents.hull(target.hull)
    left, right = [], []
    for i in range(len(own.states)-1):
        a = _segment_body(own.states[i], own.states[i+1], own_segment_shapes[i],
                          own.hull, config, expanded=expanded)
        b = _segment_body(target.states[i], target.states[i+1], target_shape,
                          target.hull, config, expanded=expanded)
        if a is None or b is None or a.circumscribed or b.circumscribed:
            return scalar()
        left.append(a)
        right.append(b)
    try:
        gaps = _batch_gaps(left, right)
    except (ValueError, OverflowError, FloatingPointError):
        return scalar()
    conflicts = np.flatnonzero(gaps <= config.separation_tolerance_m)
    minimum = float(gaps.min())
    if conflicts.size:
        return LayerScreen(ScreenStatus.POTENTIAL_CONFLICT,
                           "continuous_axis_separation_not_established",
                           minimum, own.states[int(conflicts[0])].time_s, 0)
    return LayerScreen(ScreenStatus.NO_NOMINAL_CONFLICT, "conditional_chord_separation",
                       minimum, circular_fallback_segments=0)


def _scalar_screen_layer(
    own: VesselPath, target: VesselPath, own_segment_shapes: Sequence[BodyExtents],
    config: DomainScreenConfig, *, expanded: bool,
) -> LayerScreen:
    assert own.hull is not None and target.hull is not None
    target_shape = BodyExtents.hull(target.hull)
    first_possible = None
    minimum = float("inf")
    fallback = 0
    incomplete = False
    for i in range(len(own.states)-1):
        a = _segment_body(own.states[i], own.states[i+1],
                          own_segment_shapes[i], own.hull,
                          config, expanded=expanded)
        b = _segment_body(target.states[i], target.states[i+1], target_shape, target.hull,
                          config, expanded=expanded)
        if a is None or b is None:
            incomplete = True
            continue
        fallback += int(a.circumscribed or b.circumscribed)
        try:
            gap = _segment_gap(a, b)
        except (ValueError, OverflowError):
            incomplete = True
            continue
        minimum = min(minimum, gap)
        if gap <= config.separation_tolerance_m and first_possible is None:
            first_possible = own.states[i].time_s
    if first_possible is not None:
        # Positive evidence of possible conflict in available segments is not
        # suppressed by missing evidence elsewhere; minimum is incomplete.
        reason = "possible_intrusion_in_checked_segments" if incomplete else (
            "continuous_axis_separation_not_established"
        )
        return LayerScreen(ScreenStatus.POTENTIAL_CONFLICT, reason,
                           None if incomplete else minimum, first_possible, fallback)
    if incomplete:
        return LayerScreen(ScreenStatus.UNKNOWN, "missing_uncertainty_or_invalid_segment",
                           circular_fallback_segments=fallback)
    return LayerScreen(ScreenStatus.NO_NOMINAL_CONFLICT, "conditional_chord_separation",
                       minimum, circular_fallback_segments=fallback)


def screen_dynamic_domains(
    *, own: VesselPath, targets: Sequence[VesselPath], domain: DynamicDomainProfile | None,
    condition_id: str, now_s: float, config: DomainScreenConfig,
) -> tuple[DomainScreen, ...]:
    """Evaluate hull-hull, own-domain/target-hull and expanded own-domain layers.

    Common exact sample grid required. Target domain is not added (would double
    count arbitrary buffers); reverse the pair with target profile to assess it.
    Assessment never issues manoeuvres or claims safety/traffic completeness.
    """
    ids = [t.vessel_id for t in targets]
    if (not isfinite(now_s) or not condition_id.strip()
            or own.vessel_id in ids or len(ids) != len(set(ids))):
        raise ValueError("finite now, condition and unique distinct IDs required")
    own_error = _path_error(own, now_s, config)
    domain_error = None
    domain_shapes = ()
    hull_shapes = ()
    if own_error is None:
        assert own.hull is not None
        hull_shapes = (BodyExtents.hull(own.hull),)*(len(own.states)-1)
        if domain is None:
            domain_error = "missing_own_domain_profile"
        elif own.profile_id != domain.profile_id or own.hull != domain.hull:
            domain_error = "own_profile_or_hull_mismatch"
        else:
            try:
                # Bound the sizing speed by both endpoint speeds and the
                # actual centre chord speed, so mismatched velocity/position
                # forecasts cannot silently shrink the domain on an interval.
                domain_shapes = tuple(
                    domain.extents(
                        max(hypot(*a.ground_velocity_mps), hypot(*b.ground_velocity_mps),
                            hypot(*_sub(b.position_m, a.position_m))/(b.time_s-a.time_s)),
                        condition_id=condition_id,
                    )
                    for a, b in zip(own.states, own.states[1:])
                )
            except (ValueError, OverflowError):
                domain_error = "manoeuvring_scenario_out_of_scope"
    reports = []
    for target in targets:
        error = own_error or _path_error(target, now_s, config)
        if error is None and (
            len(own.states) != len(target.states)
            or any(a.time_s != b.time_s for a, b in zip(own.states, target.states))
        ):
            error = "own_target_prediction_grid_mismatch"
        if error is not None:
            unknown = _unknown(error)
            reports.append(DomainScreen(target.vessel_id, unknown, unknown, unknown,
                                        target.covariance_scope))
            continue
        hull_result = _screen_layer(own, target, hull_shapes, config, expanded=False)
        if domain_error is None:
            nominal = _screen_layer(own, target, domain_shapes, config, expanded=False)
            expanded = _screen_layer(own, target, domain_shapes, config, expanded=True)
        else:
            nominal = expanded = _unknown(domain_error)
        reports.append(DomainScreen(target.vessel_id, hull_result, nominal, expanded,
                                    target.covariance_scope))
    return tuple(reports)
