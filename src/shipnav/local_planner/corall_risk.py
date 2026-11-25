"""CORALL-style risk score baseline, adapted from the MIT-licensed CORALL project.

Source: https://github.com/Klins101/CORALL
The source risk model averages Z-shaped membership scores for |DCPA|, |TCPA|,
and range. This adapter accepts SI units and performs the upstream NM/hour
conversions explicitly.
"""

from __future__ import annotations

import numpy as np


def z_membership(x: float | np.ndarray, a: float, b: float) -> float | np.ndarray:
    """Z-shaped membership: 1 at/below a, decreasing to 0 at/above b."""
    if a >= b:
        raise ValueError("a must be smaller than b.")
    values = np.asarray(x, dtype=float)
    result = np.zeros_like(values, dtype=float)
    result[values <= a] = 1.0
    first = (values > a) & (values <= (a + b) / 2.0)
    result[first] = 1.0 - 2.0 * ((values[first] - a) / (b - a)) ** 2
    second = (values > (a + b) / 2.0) & (values <= b)
    result[second] = 2.0 * ((values[second] - b) / (b - a)) ** 2
    if np.isscalar(x):
        return float(result)
    return result


def corall_risk_score(
    dcpa_m: float | np.ndarray,
    tcpa_s: float | np.ndarray,
    distance_m: float | np.ndarray,
) -> float | np.ndarray:
    """Compute the CORALL risk baseline from DCPA/TCPA/range in SI units.

    Output is in [0, 1]; larger values indicate higher risk in the source model.
    This is a baseline score, not a stand-alone collision safety certificate.

    Unit normalization is deliberate: CORALL's risk thresholds are expressed in
    nautical miles and hours. Its simulation loop derives TCPA from nautical-mile
    positions divided by nautical-mile-per-second relative speed (seconds), but
    passes that value directly to the risk function. This adapter converts TCPA
    seconds to hours before applying the source thresholds, avoiding that unit
    mismatch. It is therefore a corrected SI-facing adaptation, not bit-for-bit
    reproduction of the upstream simulation loop.
    """
    dcpa_nm = np.abs(np.asarray(dcpa_m, dtype=float)) / 1852.0
    tcpa_h = np.abs(np.asarray(tcpa_s, dtype=float)) / 3600.0
    distance_nm = np.asarray(distance_m, dtype=float) / 1852.0

    risk_dcpa = z_membership(dcpa_nm, 443.0 / 1852.0, 926.0 / 1852.0)
    risk_tcpa = z_membership(tcpa_h, 180.0 / 3600.0, 360.0 / 3600.0)
    risk_distance = z_membership(distance_nm, 148.16 / 1852.0, 463.0 / 1852.0)
    result = (np.asarray(risk_dcpa) + np.asarray(risk_tcpa) + np.asarray(risk_distance)) / 3.0
    if np.isscalar(dcpa_m) and np.isscalar(tcpa_s) and np.isscalar(distance_m):
        return float(result)
    return result
