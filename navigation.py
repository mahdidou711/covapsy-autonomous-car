"""CoVAPSy navigation: pure computation of steering and speed."""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import config


# ---------------------------------------------------------------------------
# Internal utilities
# ---------------------------------------------------------------------------

def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def _mean_valid(values: Sequence[float]) -> Optional[float]:
    # Keep only strictly positive distances before averaging.
    valid_values = [float(v) for v in values if v > 0]  # ignore lidar zeros
    if not valid_values:
        return None
    return float(sum(valid_values)) / float(len(valid_values))


def _sector_mean(scan: Sequence[float], bounds: Tuple[int, int]) -> Optional[float]:
    start_idx, end_idx = bounds  # inclusive bounds
    # Extract the requested sector, then delegate invalid measurement filtering.
    return _mean_valid([scan[idx] for idx in range(start_idx, end_idx + 1)])


# ---------------------------------------------------------------------------
# Direction
# ---------------------------------------------------------------------------

def calculer_direction(
    scan: Optional[Sequence[float]],
    k: float,
    eps: float,
    kd: float = 0.0,
    e_prev: float = 0.0,
    dt: float = 0.020,
    k_ahead: float = 0.0,
) -> tuple:
    """Normalized steering angle in degrees (PD controller + anticipation).

    P law   : k * (G_lat - D_lat) / (G_lat + D_lat + eps)
    D law   : kd * (e(t) - e_prev) / dt
    Anticipation : k_ahead * (G_ahead - D_ahead) / (G_ahead + D_ahead + eps)
    G is the left side and D is the right side.
    Returns (angle, e_current). e_current must be stored by the caller.
    Returns (0.0, e_prev) if the scan is missing or both side sectors are invalid.
    """
    if scan is None:
        return 0.0, e_prev

    g = _sector_mean(scan, config.DIR_LEFT_SECTOR)   # left sector scan[30..60]
    d = _sector_mean(scan, config.DIR_RIGHT_SECTOR)  # right sector scan[300..330]

    if g is None and d is None:
        return 0.0, e_prev  # no usable side

    # Neutralization when only one side is valid
    if g is None:
        g = d
    elif d is None:
        d = g

    # P + D term on the side sectors
    e = (g - d) / (g + d + eps)
    angle = k * e + kd * (e - e_prev) / dt

    # Anticipation term: sectors closer to the front, scan[10..25] / scan[335..350]
    if k_ahead != 0.0:
        g_ahead = _sector_mean(scan, config.AHEAD_LEFT_SECTOR)
        d_ahead = _sector_mean(scan, config.AHEAD_RIGHT_SECTOR)
        if g_ahead is None and d_ahead is None:
            pass  # front sectors empty, ignored
        else:
            if g_ahead is None:
                g_ahead = d_ahead
            elif d_ahead is None:
                d_ahead = g_ahead
            e_ahead = (g_ahead - d_ahead) / (g_ahead + d_ahead + eps)
            angle += k_ahead * e_ahead

    return _clamp(angle, -config.STEER_ANGLE_MAX_DEG, config.STEER_ANGLE_MAX_DEG), e


# ---------------------------------------------------------------------------
# Speed
# ---------------------------------------------------------------------------

def calculer_vitesse(scan: Optional[Sequence[float]], front_min: Optional[float]) -> float:
    """Target speed in m/s, exponential law with a front term.

    front_min : minimum front distance in mm, provided by main.py.
    Returns 0.0 if the scan is invalid.
    """
    if scan is None or not any(dist > 0 for dist in scan):
        return 0.0

    s_g = _sector_mean(scan, config.SPEED_LEFT_SECTOR)   # left speed sector
    s_d = _sector_mean(scan, config.SPEED_RIGHT_SECTOR)  # right speed sector

    # Lateral term
    if s_g is None and s_d is None:
        v_lat = config.VITESSE_PLANCHER
    else:
        if s_g is None:
            s_g = s_d
        elif s_d is None:
            s_d = s_g

        # Measure the relative left/right gap to slow down more in tight corners.
        contraste = abs(s_g - s_d)
        contraste_max = max(s_g, s_d)
        r = contraste / (contraste_max + config.SPEED_EPS)
        v_lat = config.VITESSE_PLANCHER + (
            config.VITESSE_CROISIERE - config.VITESSE_PLANCHER
        ) * math.exp(-config.SPEED_ALPHA * r)

    # Front term
    if front_min is None or front_min <= 0:
        f_front = 1.0
    else:
        # Progressively reduce speed as a front obstacle gets closer.
        f_front = min(1.0, front_min / config.FRONT_D_REF_MM)

    v = v_lat * f_front
    v_min = config.VITESSE_PLANCHER * f_front if f_front > 0 else 0.0
    return _clamp(v, v_min, config.VITESSE_CROISIERE)


# ---------------------------------------------------------------------------
# Logging / debug utility
# ---------------------------------------------------------------------------

def get_lateral_means(scan: Optional[Sequence[float]]) -> Tuple[Optional[float], Optional[float]]:
    """Return (left, right) over the steering sectors, for logging only."""
    if scan is None:
        return None, None
    g = _sector_mean(scan, config.DIR_LEFT_SECTOR)
    d = _sector_mean(scan, config.DIR_RIGHT_SECTOR)
    return g, d
