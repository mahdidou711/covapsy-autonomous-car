"""Servo/ESC control for the runtime."""

import time  # reverse timing delays

import numpy as np  # np.sign for the reverse angle choice

from rpi_hardware_pwm import HardwarePWM  # Raspberry Pi hardware PWM
import config  # calibrations and thresholds
from steering import angle_deg_to_duty, clamp  # angle -> PWM conversion and saturation

sonar_module = None  # conditional import of the rear sonar
if getattr(config, "SONAR_ACTIF", False):
    import sonar as sonar_module


class Actuators:

    def __init__(self):
        # Channel 0 = ESC, channel 1 = servo.
        self.pwm_prop = HardwarePWM(pwm_channel=config.PWM_PROP_CHANNEL, hz=config.PWM_HZ)  # propulsion
        self.pwm_dir = HardwarePWM(pwm_channel=config.PWM_DIR_CHANNEL, hz=config.PWM_HZ)  # steering
        # Start in neutral with straight wheels.
        self.pwm_prop.start(config.ESC_DUTY_NEUTRAL)  # ESC armed at neutral
        self.pwm_dir.start(config.SERVO_DUTY_CENTER)  # servo centered

    def set_direction(self, angle_deg: float):
        # Logical convention: + = right.
        dc = angle_deg_to_duty(-angle_deg)  # mechanical inversion
        self.pwm_dir.change_duty_cycle(dc)  # send servo PWM

    def _speed_ms_to_duty(self, ms: float) -> float:
        # Limit the requested speed to the range supported by the PWM mapping.
        ms = max(-config.ESC_SPEED_SCALE_MS, min(ms, config.ESC_SPEED_SCALE_MS))
        if ms == 0:
            # 0 m/s maps to the ESC neutral.
            dc = config.ESC_DUTY_NEUTRAL
        elif ms > 0:
            # Forward: start from neutral, then add the deadband and the useful delta.
            delta = ms * config.ESC_PWM_RANGE / config.ESC_SPEED_SCALE_MS
            dc = config.ESC_DUTY_NEUTRAL + config.ESC_FWD_DEADBAND + delta
        else:
            # Reverse: subtract the same delta around neutral.
            delta = abs(ms) * config.ESC_PWM_RANGE / config.ESC_SPEED_SCALE_MS
            dc = config.ESC_DUTY_NEUTRAL - (config.ESC_FWD_DEADBAND + delta)
        return clamp(dc, config.DUTY_MIN_CLAMP, config.DUTY_MAX_CLAMP)

    def set_vitesse(self, ms: float):
        # Convert the logical speed to an ESC duty cycle before sending it.
        dc = self._speed_ms_to_duty(ms)
        self.pwm_prop.change_duty_cycle(dc)  # send ESC PWM

    def reculer(self, scan=None, duree_s=None):
        """Blocking reverse. Computes the escape angle with np.sign on the side sectors."""
        if duree_s is None:
            duree_s = config.REVERSE_DUREE_S

        # --- Angle selection ---
        angle_deg = 0.0
        left_space = 0.0
        right_space = 0.0
        if scan is not None:
            # Read the two side sectors used to choose the reverse side.
            ls, le = config.ESCAPE_LEFT_SECTOR
            rs, re = config.ESCAPE_RIGHT_SECTOR
            left_vals  = [scan[i] for i in range(ls, le) if scan[i] > 0]
            right_vals = [scan[i] for i in range(rs, re) if scan[i] > 0]
            left_space  = float(np.mean(left_vals)) if left_vals else 0.0
            right_space = float(np.mean(right_vals)) if right_vals else 0.0
            # Compare right and left space to choose between steering and straight reverse.
            delta = right_space - left_space
            if abs(delta) >= config.ESCAPE_SYMMETRY_MM:
                angle_deg = -float(np.sign(delta)) * config.STEER_ANGLE_MAX_DEG

        # --- Minimum pivot clearance guard ---
        if angle_deg < 0 and left_space < config.ESCAPE_MIN_PIVOT_MM:
            angle_deg = 0.0  # not enough left clearance to pivot, reverse straight
        elif angle_deg > 0 and right_space < config.ESCAPE_MIN_PIVOT_MM:
            angle_deg = 0.0  # not enough right clearance to pivot, reverse straight

        # --- Initial steering ---
        self.set_direction(angle_deg)

        # --- ESC double-tap sequence with intermediate neutral ---
        self.pwm_prop.change_duty_cycle(config.ESC_DUTY_REV_START)  # tap 1
        time.sleep(config.REVERSE_TAP_S)
        self.set_direction(angle_deg)

        self.pwm_prop.change_duty_cycle(config.ESC_DUTY_NEUTRAL)    # neutral 1
        time.sleep(config.REVERSE_TAP_S)
        self.set_direction(angle_deg)

        self.pwm_prop.change_duty_cycle(config.ESC_DUTY_REV_START)  # tap 2
        time.sleep(config.REVERSE_TAP_S)
        self.set_direction(angle_deg)

        self.pwm_prop.change_duty_cycle(config.ESC_DUTY_NEUTRAL)    # neutral 2 before the stable phase
        time.sleep(config.REVERSE_TAP_S)
        self.set_direction(angle_deg)

        # --- Stable reverse + sonar ---
        self.pwm_prop.change_duty_cycle(config.ESC_DUTY_REV_STABLE)
        t0 = time.monotonic()
        while time.monotonic() - t0 < duree_s:
            # Reapply the steering on every loop during the stable reverse.
            self.set_direction(angle_deg)
            if sonar_module:
                # Stop reversing if the rear sonar sees a close obstacle.
                dist = sonar_module.get_sonar_arriere()
                if dist is not None and 1 < dist < config.SONAR_ARRIERE_SEUIL_CM:
                    print(f"[SONAR] Rear obstacle at {dist}cm, reverse stopped.")
                    break
            time.sleep(0.02)

        # --- Final neutral ---
        self.pwm_prop.change_duty_cycle(config.ESC_DUTY_NEUTRAL)
        return angle_deg

    def stop(self):
        # Each step is isolated so that the stop completes even if one output fails.
        try:
            self.set_direction(0)  # straight wheels
        except Exception:
            pass
        try:
            self.pwm_prop.change_duty_cycle(config.ESC_DUTY_NEUTRAL)  # ESC neutral
        except Exception:
            pass
        try:
            self.pwm_dir.stop()  # stop servo PWM
        except Exception:
            pass
        try:
            self.pwm_prop.stop()  # stop ESC PWM
        except Exception:
            pass
