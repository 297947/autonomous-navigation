"""Offline dynamic model averaging over P5.1 motion forecasts, one bank per observer."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import dist, exp, isfinite

from shipnav.local_planner.dynamic_domain import (
    DomainScreenConfig,
    DynamicDomainProfile,
    VesselPath,
    screen_dynamic_domains,
)
from shipnav.local_planner.target_tracking import (
    IngestStatus,
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
    TrackPrediction,
)
from shipnav.local_planner.traffic_screen import ScreenStatus


@dataclass(frozen=True)
class Forecast:
    cv: TrackPrediction
    turn: TrackPrediction
    turn_weight: float

    def finite_turn_positions(self, duration_s: float) -> tuple[tuple[float, float], ...]:
        """Blend CV with CTRV followed by tangent motion at a sampled forecast time."""
        if not self.turn.points or not self.cv.points:
            return ()
        stop = self.turn.points[0].time_s + duration_s
        if self.turn.points[0].time_s != self.turn.observed_at_s or duration_s < 0:
            raise ValueError("need a fresh zero-offset sample and nonnegative duration")
        anchor = next((p for p in self.turn.points if p.time_s == stop), None)
        if anchor is None:
            raise ValueError("duration must be on the forecast grid")
        w = self.turn_weight
        x, y = anchor.position_m
        u, v = anchor.ground_velocity_mps
        result = []
        for point, mixed in zip(self.cv.points, self.positions_m, strict=True):
            dt = point.time_s - stop
            a, b = point.position_m
            result.append(mixed if dt <= 0 else (
                (1-w)*a + w*(x + dt*u), (1-w)*b + w*(y + dt*v),
            ))
        return tuple(result)

    @property
    def positions_m(self) -> tuple[tuple[float, float], ...]:
        """Point estimates for error scoring only. Never screen the averaged path."""
        w = self.turn_weight
        return tuple(
            ((1-w)*x + w*u, (1-w)*y + w*v)
            for a, b in zip(self.cv.points, self.turn.points, strict=True)
            for (x, y), (u, v) in [(a.position_m, b.position_m)]
        ) if self.cv.points and self.turn.points else ()


class MotionBank:
    """Discounted Gaussian predictive likelihood, using only past accepted reports."""

    def __init__(self, config: TrackingConfig, *, sigma_m: float, discount: float):
        if not isfinite(sigma_m) or sigma_m <= 0 or not 0 < discount <= 1:
            raise ValueError("require positive position scale and discount in (0, 1]")
        self._tracker = TargetTracker(config)
        self._history: dict[str, tuple[float, float]] = {}
        self.sigma_m = sigma_m
        self.discount = discount

    def _pair(self, key, now, offsets):
        def predict(model):
            return self._tracker.predict(key, now_s=now, offsets_s=offsets, model=model)

        return predict(MotionModel.CV), predict(MotionModel.CTRV)

    def ingest(self, report: Observation, *, received_at_s: float) -> IngestStatus:
        key, now = report.target_id, report.observed_at_s
        odds = 0.0
        if key in self._history:
            last, previous = self._history[key]
            dt = now - last
            cfg = self._tracker.config
            if 0 < dt <= min(cfg.max_turn_observation_gap_s, cfg.max_extrapolation_s):
                cv, turn = self._pair(key, last, (dt,))
                if cv.points and turn.used_model == MotionModel.CTRV:
                    # Bound evidence from individual outliers and allow mode changes.
                    def loss(prediction):
                        error = dist(report.position_m, prediction.points[0].position_m)
                        return 0.5 * min(10.0, error / self.sigma_m)**2

                    update = self.discount * previous + loss(cv) - loss(turn)
                    odds = max(-8.0, min(8.0, update))
        status = self._tracker.ingest(report, received_at_s=received_at_s)
        if status == IngestStatus.ACCEPTED:
            self._history[key] = (now, odds)
        return status

    def predict(self, key: str, *, now_s: float, offsets_s: Sequence[float]) -> Forecast:
        cv, turn = self._pair(key, now_s, offsets_s)
        weight = 0.0
        if turn.used_model == MotionModel.CTRV:
            weight = 1 / (1 + exp(-self.discount * self._history[key][1]))
        return Forecast(cv, turn, weight)


def screen_modes(
    own: VesselPath, forecasts: dict[str, Forecast], *, expected_ids: set[str],
    domain: DynamicDomainProfile, condition_id: str, now_s: float, config: DomainScreenConfig,
    # Independent measured heading, heading bound (rad), position bound (m).
    bounds: dict[str, tuple[float, float, float]],
) -> dict[str, dict[MotionModel, ScreenStatus]]:
    """Shadow screen. A missing report is unknown. Never prune a low-weight mode."""
    if not expected_ids or set(forecasts) - expected_ids or own.vessel_id in expected_ids:
        raise ValueError("require a nonempty, consistent peer roster")
    result = {}
    for key in sorted(expected_ids):
        statuses = {}
        result[key] = statuses
        for mode in (MotionModel.CV, MotionModel.CTRV):
            statuses[mode] = ScreenStatus.UNKNOWN
            if key not in forecasts or key not in bounds:
                continue
            f = forecasts[key]
            pred = f.cv if mode == MotionModel.CV else f.turn
            if (pred.target_id != key or pred.used_model != mode
                    or pred.observed_at_s != now_s or not pred.points):
                continue
            heading, angular, position = bounds[key]
            n = len(pred.points)
            target = VesselPath.from_prediction(
                pred, headings_rad=(heading,)*n, heading_error_bounds_rad=(angular,)*n,
                position_error_bounds_m=(position,)*n,
            )
            screen, = screen_dynamic_domains(
                own=own, targets=(target,), domain=domain, condition_id=condition_id,
                now_s=now_s, config=config,
            )
            statuses[mode] = screen.status
    return result


def aggregate_screen(screens: dict[str, dict[MotionModel, ScreenStatus]]) -> ScreenStatus:
    """Any conflict vetoes. Require both modes for every roster member for nominal clear."""
    modes = (MotionModel.CV, MotionModel.CTRV)
    statuses = [row.get(mode, ScreenStatus.UNKNOWN) for row in screens.values() for mode in modes]
    if ScreenStatus.POTENTIAL_CONFLICT in statuses:
        return ScreenStatus.POTENTIAL_CONFLICT
    if statuses and all(s == ScreenStatus.NO_NOMINAL_CONFLICT for s in statuses):
        return ScreenStatus.NO_NOMINAL_CONFLICT
    return ScreenStatus.UNKNOWN
