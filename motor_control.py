#!/usr/bin/env python3
"""Four-wheel mecanum drive control for the Raspberry Pi."""

from __future__ import annotations

import math
import threading
from collections.abc import Callable
from typing import Any


# BCM GPIO pin numbers. Each tuple is (forward input, backward input, enable).
MOTOR_PINS = {
    "front_right": (27, 17, 18),  # Motor 1
    "rear_right": (6, 5, 12),     # Motor 2
    "rear_left": (26, 21, 19),    # Motor 3
    "front_left": (20, 16, 13),   # Motor 4
}


def _control_value(value: float, name: str) -> float:
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return max(-1.0, min(1.0, value))


def field_to_robot(
    strafe: float,
    forward: float,
    heading_degrees: float,
) -> tuple[float, float]:
    """Rotate a field-relative movement vector into robot coordinates."""
    heading = math.radians(float(heading_degrees))
    x = _control_value(strafe, "strafe")
    y = _control_value(forward, "forward")
    robot_strafe = x * math.cos(heading) + y * math.sin(heading)
    robot_forward = -x * math.sin(heading) + y * math.cos(heading)
    return robot_strafe, robot_forward


def mix_mecanum(
    strafe: float,
    forward: float,
    rotation: float,
    max_speed: float = 1.0,
) -> dict[str, float]:
    """Convert robot movement into normalized signed wheel speeds.

    Positive strafe moves right, positive forward moves forward, and positive
    rotation turns clockwise. Returned wheel speeds are between -1 and 1.
    """
    x = _control_value(strafe, "strafe")
    y = _control_value(forward, "forward")
    turn = _control_value(rotation, "rotation")
    speed_limit = float(max_speed)
    if not math.isfinite(speed_limit) or not 0.0 <= speed_limit <= 1.0:
        raise ValueError("max_speed must be between 0 and 1")

    wheels = {
        "front_right": y - x - turn,
        "rear_right": y + x - turn,
        "rear_left": y - x + turn,
        "front_left": y + x + turn,
    }
    scale = max(1.0, *(abs(value) for value in wheels.values()))
    return {
        wheel: (value / scale) * speed_limit
        for wheel, value in wheels.items()
    }


class MecanumDrive:
    """Own and safely control the four GPIO motor devices."""

    def __init__(self, motor_factory: Callable[..., Any] | None = None) -> None:
        if motor_factory is None:
            from gpiozero import Motor

            motor_factory = Motor

        self._lock = threading.RLock()
        self._closed = False
        self._motors = {
            wheel: motor_factory(
                forward=forward_pin,
                backward=backward_pin,
                enable=enable_pin,
                pwm=True,
            )
            for wheel, (forward_pin, backward_pin, enable_pin) in MOTOR_PINS.items()
        }

    @staticmethod
    def _set_motor(motor: Any, speed: float) -> None:
        if speed > 0:
            motor.forward(speed)
        elif speed < 0:
            motor.backward(-speed)
        else:
            motor.stop()

    def drive(
        self,
        strafe: float,
        forward: float,
        rotation: float,
        max_speed: float = 1.0,
    ) -> dict[str, float]:
        wheel_speeds = mix_mecanum(strafe, forward, rotation, max_speed)
        with self._lock:
            if self._closed:
                raise RuntimeError("drive is closed")
            for wheel, speed in wheel_speeds.items():
                self._set_motor(self._motors[wheel], speed)
        return wheel_speeds

    def stop(self) -> None:
        with self._lock:
            if not self._closed:
                for motor in self._motors.values():
                    motor.stop()

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            for motor in self._motors.values():
                motor.stop()
                motor.close()
            self._closed = True
