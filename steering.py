"""Angle to servo duty cycle conversion."""

import config  # servo calibrations and PWM bounds


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x  # generic saturation


def angle_deg_to_duty(angle_deg: float) -> float:
    """Convert a logical angle to a calibrated PWM value."""
    # Safe fallback if the maximum calibration is missing.
    amax = float(getattr(config, "STEER_ANGLE_MAX_DEG", 18.0))  # maximum servo angle
    angle_deg = clamp(angle_deg, -amax, amax)  # saturate before interpolation

    # Map the angle to a normalized range convenient for interpolation.
    x = angle_deg / amax if amax > 0 else 0.0  # -1 left, 0 center, +1 right

    # Asymmetric interpolation around the calibrated center.
    if x >= 0:
        duty = config.SERVO_DUTY_CENTER + x * (config.SERVO_DUTY_MAX - config.SERVO_DUTY_CENTER)  # right side
    else:
        duty = config.SERVO_DUTY_CENTER + x * (config.SERVO_DUTY_CENTER - config.SERVO_DUTY_MIN)  # left side

    return clamp(duty, config.DUTY_MIN_CLAMP, config.DUTY_MAX_CLAMP)  # final safety
