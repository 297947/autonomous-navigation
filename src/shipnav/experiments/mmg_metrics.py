"""Maneuvering-trial metrics for MMG benchmark comparisons.

These metrics describe simulated responses; they do not establish model validity
without trusted reference data for the same ship, loading condition and scale.
"""
from __future__ import annotations

from collections.abc import Sequence
from math import cos, hypot, pi, sin
from typing import Any

import numpy as np


def wrap_pi(angle_rad: float) -> float:
    """Wrap an angular difference to [-pi, pi)."""
    return (float(angle_rad) + pi) % (2.0 * pi) - pi


def path_length(rows: Sequence[dict[str, Any]]) -> float:
    return sum(
        hypot(float(b["x_m"]) - float(a["x_m"]), float(b["y_m"]) - float(a["y_m"]))
        for a, b in zip(rows, rows[1:])
    )


def _interpolate_at_heading(
    rows: Sequence[dict[str, Any]], target_change_rad: float
) -> dict[str, float] | None:
    if len(rows) < 2:
        return None
    h0 = float(rows[0]["heading_unwrapped_rad"])
    for left, right in zip(rows, rows[1:]):
        h_left = float(left["heading_unwrapped_rad"]) - h0
        h_right = float(right["heading_unwrapped_rad"]) - h0
        if h_left == h_right:
            continue
        if min(h_left, h_right) <= target_change_rad <= max(h_left, h_right):
            ratio = (target_change_rad - h_left) / (h_right - h_left)
            return {
                "time_s": float(left["time_s"]) + ratio * (
                    float(right["time_s"]) - float(left["time_s"])
                ),
                "x_m": float(left["x_m"]) + ratio * (
                    float(right["x_m"]) - float(left["x_m"])
                ),
                "y_m": float(left["y_m"]) + ratio * (
                    float(right["y_m"]) - float(left["y_m"])
                ),
            }
    return None


def maneuver_metrics(
    rows: Sequence[dict[str, Any]],
    mode: str,
    *,
    turn_sign: int = 1,
    zigzag_switches: Sequence[dict[str, Any]] = (),
) -> dict[str, Any]:
    if len(rows) < 2:
        raise ValueError("At least two state samples are required.")
    if turn_sign not in (-1, 1):
        raise ValueError("turn_sign must be -1 or 1.")
    if mode not in {"straight", "turning", "zigzag"}:
        raise ValueError("mode must be 'straight', 'turning', or 'zigzag'.")

    x0, y0 = float(rows[0]["x_m"]), float(rows[0]["y_m"])
    heading0 = float(rows[0]["heading_unwrapped_rad"])
    cross_track = [
        -(float(row["x_m"]) - x0) * sin(heading0)
        + (float(row["y_m"]) - y0) * cos(heading0)
        for row in rows
    ]
    speeds = [
        hypot(float(row["surge_mps"]), float(row["sway_mps"]))
        for row in rows
    ]
    heading_change = [
        float(row["heading_unwrapped_rad"]) - heading0 for row in rows
    ]
    result: dict[str, Any] = {
        "sample_count": len(rows),
        "duration_s": float(rows[-1]["time_s"]) - float(rows[0]["time_s"]),
        "path_length_m": path_length(rows),
        "initial_speed_mps": speeds[0],
        "final_speed_mps": speeds[-1],
        "speed_change_mps": speeds[-1] - speeds[0],
        "max_abs_yaw_rate_radps": max(abs(float(row["yaw_rate_radps"])) for row in rows),
        "final_heading_change_deg": heading_change[-1] * 180.0 / pi,
        "max_abs_cross_track_m": max(abs(value) for value in cross_track),
        "max_heading_change_deg": max(heading_change) * 180.0 / pi,
        "min_heading_change_deg": min(heading_change) * 180.0 / pi,
    }

    if mode == "turning":
        result["turn_direction_consistent"] = turn_sign * heading_change[-1] > 0.0
        at_90 = _interpolate_at_heading(rows, turn_sign * pi / 2.0)
        at_180 = _interpolate_at_heading(rows, turn_sign * pi)
        if at_90 is None:
            advance_90 = transfer_90 = None
        else:
            dx_90, dy_90 = at_90["x_m"] - x0, at_90["y_m"] - y0
            advance_90 = dx_90 * cos(heading0) + dy_90 * sin(heading0)
            transfer_90 = -dx_90 * sin(heading0) + dy_90 * cos(heading0)
        if at_180 is None:
            tactical_diameter = None
        else:
            dx_180, dy_180 = at_180["x_m"] - x0, at_180["y_m"] - y0
            transfer_180 = -dx_180 * sin(heading0) + dy_180 * cos(heading0)
            tactical_diameter = abs(transfer_180)
        result["advance_90_m"] = advance_90
        result["transfer_90_m"] = transfer_90
        result["tactical_diameter_180_m"] = tactical_diameter
        result["time_to_90_deg_s"] = None if at_90 is None else at_90["time_s"]
        result["time_to_180_deg_s"] = None if at_180 is None else at_180["time_s"]

    if mode == "zigzag":
        overshoots: list[dict[str, float]] = []
        for index, event in enumerate(zigzag_switches):
            start = int(event["step_index"])
            end = (
                int(zigzag_switches[index + 1]["step_index"])
                if index + 1 < len(zigzag_switches)
                else len(rows) - 1
            )
            if start >= len(rows) or end <= start:
                continue
            target = float(event["target_heading_change_rad"])
            segment = heading_change[start : end + 1]
            if int(event["new_direction"]) < 0:
                peak = max(segment)
                overshoot = max(0.0, peak - target)
            else:
                trough = min(segment)
                overshoot = max(0.0, target - trough)
            overshoots.append({
                "switch_time_s": float(rows[start]["time_s"]),
                "target_heading_deg": target * 180.0 / pi,
                "overshoot_deg": overshoot * 180.0 / pi,
            })
        result["zigzag_switch_count"] = len(zigzag_switches)
        result["overshoot_angles"] = overshoots
        result["max_overshoot_deg"] = (
            max((item["overshoot_deg"] for item in overshoots), default=None)
        )

    return result


def compare_traces(
    reference: Sequence[dict[str, Any]],
    candidate: Sequence[dict[str, Any]],
) -> dict[str, float]:
    """Compute paired trajectory differences for identical time/control samples."""
    if len(reference) != len(candidate) or len(reference) < 2:
        raise ValueError("Traces must have the same sample count and at least two samples.")
    position_sq: list[float] = []
    heading_sq: list[float] = []
    surge_sq: list[float] = []
    yaw_sq: list[float] = []
    for ref, test in zip(reference, candidate):
        if abs(float(ref["time_s"]) - float(test["time_s"])) > 1e-8:
            raise ValueError("Trace timestamps do not match.")
        dx = float(ref["x_m"]) - float(test["x_m"])
        dy = float(ref["y_m"]) - float(test["y_m"])
        position_sq.append(dx * dx + dy * dy)
        heading_sq.append(wrap_pi(
            float(ref["heading_rad"]) - float(test["heading_rad"])
        ) ** 2)
        surge_sq.append(
            (float(ref["surge_mps"]) - float(test["surge_mps"])) ** 2
        )
        yaw_sq.append(
            (float(ref["yaw_rate_radps"]) - float(test["yaw_rate_radps"])) ** 2
        )
    n = float(len(reference))
    return {
        "position_rmse_m": (sum(position_sq) / n) ** 0.5,
        "heading_rmse_deg": (sum(heading_sq) / n) ** 0.5 * 180.0 / pi,
        "surge_rmse_mps": (sum(surge_sq) / n) ** 0.5,
        "yaw_rate_rmse_radps": (sum(yaw_sq) / n) ** 0.5,
    }


def compare_traces_interpolated(
    reference: Sequence[dict[str, Any]],
    candidate: Sequence[dict[str, Any]],
) -> dict[str, float | int]:
    """Compare traces sampled at different times without extrapolating candidate data."""
    if len(reference) < 2 or len(candidate) < 2:
        raise ValueError("Reference and candidate traces need at least two samples.")
    ref_time = np.asarray([float(row["time_s"]) for row in reference], dtype=float)
    cand_time = np.asarray([float(row["time_s"]) for row in candidate], dtype=float)
    if not np.all(np.isfinite(ref_time)) or not np.all(np.isfinite(cand_time)):
        raise ValueError("Trace timestamps must be finite.")
    if np.any(np.diff(ref_time) <= 0) or np.any(np.diff(cand_time) <= 0):
        raise ValueError("Trace timestamps must be strictly increasing.")

    overlap_start = max(float(ref_time[0]), float(cand_time[0]))
    overlap_end = min(float(ref_time[-1]), float(cand_time[-1]))
    mask = (ref_time >= overlap_start) & (ref_time <= overlap_end)
    common_time = ref_time[mask]
    if common_time.size < 2:
        raise ValueError("Traces have fewer than two reference samples in their common time interval.")

    def column(rows: Sequence[dict[str, Any]], key: str) -> np.ndarray:
        values = np.asarray([float(row[key]) for row in rows], dtype=float)
        if not np.all(np.isfinite(values)):
            raise ValueError(f"Trace field {key!r} contains non-finite values.")
        return values

    def heading_series(rows: Sequence[dict[str, Any]]) -> np.ndarray:
        if all("heading_unwrapped_rad" in row for row in rows):
            return column(rows, "heading_unwrapped_rad")
        if all("heading_rad" in row for row in rows):
            return np.unwrap(column(rows, "heading_rad"))
        raise ValueError("Trace must contain heading_unwrapped_rad or heading_rad.")

    ref_heading = heading_series(reference)[mask]
    cand_heading = np.interp(common_time, cand_time, heading_series(candidate))
    dx = column(reference, "x_m")[mask] - np.interp(common_time, cand_time, column(candidate, "x_m"))
    dy = column(reference, "y_m")[mask] - np.interp(common_time, cand_time, column(candidate, "y_m"))
    heading_error = np.asarray([wrap_pi(a - b) for a, b in zip(ref_heading, cand_heading)])
    surge_error = column(reference, "surge_mps")[mask] - np.interp(common_time, cand_time, column(candidate, "surge_mps"))
    sway_error = column(reference, "sway_mps")[mask] - np.interp(common_time, cand_time, column(candidate, "sway_mps"))
    yaw_error = column(reference, "yaw_rate_radps")[mask] - np.interp(common_time, cand_time, column(candidate, "yaw_rate_radps"))
    position_error = np.hypot(dx, dy)

    return {
        "sample_count": int(common_time.size),
        "overlap_start_s": float(common_time[0]),
        "overlap_end_s": float(common_time[-1]),
        "position_rmse_m": float(np.sqrt(np.mean(position_error**2))),
        "position_max_error_m": float(np.max(position_error)),
        "heading_rmse_deg": float(np.sqrt(np.mean(heading_error**2)) * 180.0 / pi),
        "surge_rmse_mps": float(np.sqrt(np.mean(surge_error**2))),
        "sway_rmse_mps": float(np.sqrt(np.mean(sway_error**2))),
        "yaw_rate_rmse_radps": float(np.sqrt(np.mean(yaw_error**2))),
    }
