"""P5.1 offline ENU target tracking and nominal motion prediction.

CV, constant-turn-rate/velocity (CTRV) and optional CV Kalman filtering share
one timestamped observation history. Course over ground is derived from ground
velocity; it is NOT vessel heading or hydrodynamic yaw rate.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from math import atan2, cos, hypot, isfinite, pi, sin
from typing import Sequence

import numpy as np

from shipnav.local_planner.traffic_screen import TimedTarget
from shipnav.schemas.vessel import HullEnvelope

Matrix4 = tuple[tuple[float, ...], ...]


def _covariance(value: Sequence[Sequence[float]]) -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("covariance must be finite 4x4 in [east,north,ve,vn] order")
    if not np.allclose(matrix, matrix.T, rtol=1e-9, atol=1e-10):
        raise ValueError("covariance must be symmetric")
    eig = np.linalg.eigvalsh(matrix)
    if eig.min() < -1e-9 * max(1.0, float(np.abs(eig).max())):
        raise ValueError("covariance must be positive semidefinite")
    return (matrix + matrix.T) / 2


def _matrix_tuple(matrix: np.ndarray) -> Matrix4:
    return tuple(tuple(float(v) for v in row) for row in matrix)


def _vec2(value: Sequence[float]) -> tuple[float, float]:
    if len(value) != 2 or not all(isfinite(v) for v in value):
        raise ValueError("expected finite ENU pair")
    return float(value[0]), float(value[1])


@dataclass(frozen=True)
class Observation:
    target_id: str
    observed_at_s: float
    position_m: tuple[float, float]
    ground_velocity_mps: tuple[float, float]
    envelope: HullEnvelope | None = None
    covariance_enu: Matrix4 | None = None

    def __post_init__(self) -> None:
        if not self.target_id.strip() or not isfinite(self.observed_at_s):
            raise ValueError("observation needs a nonempty ID and finite timestamp")
        object.__setattr__(self, "position_m", _vec2(self.position_m))
        object.__setattr__(self, "ground_velocity_mps", _vec2(self.ground_velocity_mps))
        if self.covariance_enu is not None:
            object.__setattr__(self, "covariance_enu", _matrix_tuple(
                _covariance(self.covariance_enu)
            ))

    @classmethod
    def from_timed_target(
        cls, target: TimedTarget, *, covariance_enu: Matrix4 | None = None
    ) -> Observation:
        """Do not assume semantics of TargetShipState.covariance; supply it explicitly."""
        state = target.state
        if target.envelope is not None and (
            (state.length_m is not None and state.length_m > target.envelope.length_overall_m)
            or (state.beam_m is not None and state.beam_m > target.envelope.maximum_beam_m)
        ):
            raise ValueError("target envelope is smaller than reported dimensions")
        return cls(
            state.target_id, target.observed_at_s, (state.x_m, state.y_m),
            (state.velocity_x_mps, state.velocity_y_mps), target.envelope, covariance_enu,
        )

    def vector(self) -> np.ndarray:
        return np.asarray((*self.position_m, *self.ground_velocity_mps), dtype=float)


@dataclass(frozen=True)
class TrackingConfig:
    max_age_s: float
    max_extrapolation_s: float
    max_turn_observation_gap_s: float
    min_course_speed_mps: float
    max_abs_turn_rate_radps: float
    acceleration_std_mps2: float
    max_position_innovation_m: float | None = None
    history_size: int = 16
    max_tracks: int = 256

    def __post_init__(self) -> None:
        positive = (self.max_age_s, self.max_extrapolation_s,
                    self.max_turn_observation_gap_s, self.min_course_speed_mps,
                    self.max_abs_turn_rate_radps)
        if not all(isfinite(v) and v > 0 for v in positive):
            raise ValueError("tracking time, speed and turn settings must be finite and positive")
        if not isfinite(self.acceleration_std_mps2) or self.acceleration_std_mps2 < 0:
            raise ValueError("acceleration_std_mps2 must be finite and nonnegative")
        if self.max_position_innovation_m is not None and (
            not isfinite(self.max_position_innovation_m) or self.max_position_innovation_m <= 0
        ):
            raise ValueError("position innovation limit must be finite and positive")
        if (type(self.history_size) is not int or self.history_size < 2
                or type(self.max_tracks) is not int or self.max_tracks < 1):
            raise ValueError("history_size >= 2 and max_tracks >= 1 are required")


class MotionModel(StrEnum):
    CV = "cv"
    CTRV = "ctrv"
    CV_KALMAN = "cv_kalman"


class IngestStatus(StrEnum):
    ACCEPTED = "accepted"
    FUTURE = "future_observation"
    STALE = "stale_observation"
    OUT_OF_ORDER = "out_of_order_or_duplicate"
    CAPACITY = "track_capacity_reached"
    INNOVATION_REJECTED = "position_innovation_rejected"


@dataclass(frozen=True)
class PredictedState:
    time_s: float
    position_m: tuple[float, float]
    ground_velocity_mps: tuple[float, float]
    covariance_enu: Matrix4 | None


@dataclass(frozen=True)
class TrackPrediction:
    target_id: str
    requested_model: MotionModel
    used_model: MotionModel | None
    status: str
    reason: str
    observed_at_s: float | None = None
    course_turn_rate_radps: float | None = None
    envelope: HullEnvelope | None = None
    covariance_scope: str = "unavailable"
    points: tuple[PredictedState, ...] = ()


def _transition(dt: float, omega: float) -> np.ndarray:
    """Exact planar constant course-turn-rate matrix, also stable as omega -> 0."""
    angle = omega * dt
    a = dt * float(np.sinc(angle / pi))
    b = dt * (angle / 2) * float(np.sinc(angle / (2 * pi))) ** 2
    return np.array([[1, 0, a, -b], [0, 1, b, a],
                     [0, 0, cos(angle), -sin(angle)],
                     [0, 0, sin(angle), cos(angle)]], dtype=float)


def _process_noise(dt: float, sigma: float) -> np.ndarray:
    # Piecewise-constant unknown acceleration over this interval.
    g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
    return sigma**2 * (g @ g.T)


def _turn_rate(history: Sequence[Observation], cfg: TrackingConfig) -> tuple[float | None, str]:
    if len(history) < 2:
        return None, "insufficient_history"
    previous, latest = history[-2:]
    dt = latest.observed_at_s - previous.observed_at_s
    if dt > cfg.max_turn_observation_gap_s:
        return None, "turn_observation_gap"
    if cfg.max_abs_turn_rate_radps * dt >= pi:
        return None, "course_wrap_ambiguous"
    if min(hypot(*previous.ground_velocity_mps), hypot(*latest.ground_velocity_mps)) < (
        cfg.min_course_speed_mps
    ):
        return None, "course_undefined_at_low_speed"
    old_e, old_n = previous.ground_velocity_mps
    new_e, new_n = latest.ground_velocity_mps
    delta = atan2(new_n, new_e) - atan2(old_n, old_e)
    omega = atan2(sin(delta), cos(delta)) / dt
    if abs(omega) > cfg.max_abs_turn_rate_radps:
        return None, "course_change_outside_configured_limit"
    return omega, "estimated_from_ground_course_history"


def _cv_kalman(history: Sequence[Observation], cfg: TrackingConfig):
    """Full 4-state measured position/ground-velocity CV filter; no default covariance."""
    if len(history) < 2 or any(o.covariance_enu is None for o in history):
        return None
    x = history[0].vector()
    p = _covariance(history[0].covariance_enu)
    identity = np.eye(4)
    for prev, obs in zip(history, history[1:]):
        dt = obs.observed_at_s - prev.observed_at_s
        f = _transition(dt, 0.0)
        x = f @ x
        p = f @ p @ f.T + _process_noise(dt, cfg.acceleration_std_mps2)
        r = _covariance(obs.covariance_enu)
        try:
            k = np.linalg.solve((p + r).T, p.T).T
        except np.linalg.LinAlgError:
            return None
        x = x + k @ (obs.vector() - x)
        # Joseph covariance update, preserving symmetry and PSD numerically.
        a = identity - k
        p = a @ p @ a.T + k @ r @ k.T
        p = (p + p.T) / 2
    return x, p


class TargetTracker:
    """Bounded, per-target ordered history using one caller-provided clock.

    Rejections do not alter history. Stale tracks remain explicitly unknown until
    a new observation or explicit removal; absence of a track is not clear water.
    """

    def __init__(self, config: TrackingConfig) -> None:
        self.config = config
        self._tracks: dict[str, list[Observation]] = {}
        self._quarantined: set[str] = set()

    def ingest(self, observation: Observation, *, received_at_s: float) -> IngestStatus:
        if not isfinite(received_at_s):
            raise ValueError("received_at_s must be finite")
        age = received_at_s - observation.observed_at_s
        if age < 0:
            return IngestStatus.FUTURE
        if age > self.config.max_age_s:
            return IngestStatus.STALE
        history = self._tracks.get(observation.target_id)
        if history is None:
            if len(self._tracks) >= self.config.max_tracks:
                return IngestStatus.CAPACITY
            history = []
            self._tracks[observation.target_id] = history
        if history and observation.observed_at_s <= history[-1].observed_at_s:
            return IngestStatus.OUT_OF_ORDER
        if history and self.config.max_position_innovation_m is not None:
            previous = history[-1]
            dt = observation.observed_at_s - previous.observed_at_s
            predicted = np.asarray(previous.position_m) + (
                dt * np.asarray(previous.ground_velocity_mps)
            )
            innovation = float(np.linalg.norm(np.asarray(observation.position_m) - predicted))
            if innovation > self.config.max_position_innovation_m:
                self._quarantined.add(observation.target_id)
                return IngestStatus.INNOVATION_REJECTED
        self._quarantined.discard(observation.target_id)
        history.append(observation)
        del history[:-self.config.history_size]
        return IngestStatus.ACCEPTED

    def target_ids(self) -> tuple[str, ...]:
        return tuple(sorted(self._tracks))

    def remove(self, target_id: str) -> bool:
        self._quarantined.discard(target_id)
        return self._tracks.pop(target_id, None) is not None

    def predict(
        self, target_id: str, *, now_s: float, offsets_s: Sequence[float],
        model: MotionModel,
    ) -> TrackPrediction:
        model = MotionModel(model)
        offsets = tuple(float(t) for t in offsets_s)
        if (not isfinite(now_s) or not offsets or
                not all(isfinite(t) and t >= 0 for t in offsets) or
                any(b <= a for a, b in zip(offsets, offsets[1:]))):
            raise ValueError("now must be finite and offsets nonempty, increasing, nonnegative")
        history = self._tracks.get(target_id)
        if not history:
            return TrackPrediction(target_id, model, None, "unknown", "no_track")
        latest = history[-1]
        age = now_s - latest.observed_at_s
        common = dict(observed_at_s=latest.observed_at_s, envelope=latest.envelope)
        if target_id in self._quarantined:
            return TrackPrediction(
                target_id, model, None, "unknown", "position_innovation_quarantine", **common
            )
        if not 0 <= age <= self.config.max_age_s:
            return TrackPrediction(target_id, model, None, "unknown", "stale_or_future", **common)
        if age + offsets[-1] > self.config.max_extrapolation_s:
            return TrackPrediction(
                target_id, model, None, "unknown", "extrapolation_limit", **common
            )
        state = latest.vector()
        cov = None if latest.covariance_enu is None else _covariance(latest.covariance_enu)
        used = model
        omega = 0.0
        reason = "constant_ground_velocity"
        if model == MotionModel.CTRV:
            rate, reason = _turn_rate(history, self.config)
            if rate is None:
                used = MotionModel.CV
            else:
                omega = rate
        elif model == MotionModel.CV_KALMAN:
            estimate = _cv_kalman(history, self.config)
            if estimate is None:
                used = MotionModel.CV
                reason = "kalman_covariance_or_history_unavailable"
            else:
                state, cov = estimate
                reason = "cv_kalman_filtered"
        points = []
        for offset in offsets:
            dt = age + offset
            f = _transition(dt, omega)
            x = f @ state
            p = None if cov is None else (
                f @ cov @ f.T + _process_noise(dt, self.config.acceleration_std_mps2)
            )
            if not np.isfinite(x).all() or (p is not None and not np.isfinite(p).all()):
                return TrackPrediction(
                    target_id, model, None, "unknown", "nonfinite_prediction", **common
                )
            points.append(PredictedState(
                now_s + offset, (float(x[0]), float(x[1])), (float(x[2]), float(x[3])),
                None if p is None else _matrix_tuple((p + p.T) / 2),
            ))
        scope = "unavailable" if cov is None else (
            "conditional_on_estimated_turn_rate_not_turn_rate_uncertainty"
            if used == MotionModel.CTRV else "nominal_cv_acceleration_prior"
        )
        return TrackPrediction(
            target_id, model, used, "predicted", reason,
            course_turn_rate_radps=omega if used == MotionModel.CTRV else None,
            covariance_scope=scope, points=tuple(points), **common,
        )

    def predict_all(
        self, *, now_s: float, offsets_s: Sequence[float], model: MotionModel
    ) -> tuple[TrackPrediction, ...]:
        return tuple(self.predict(tid, now_s=now_s, offsets_s=offsets_s, model=model)
                     for tid in self.target_ids())
