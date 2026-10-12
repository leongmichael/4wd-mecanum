#!/usr/bin/env python3
"""Web server for the Raspberry Pi mecanum robot."""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Any

from flask import Flask, jsonify, render_template, request

from motor_control import MecanumDrive, field_to_robot


COMMAND_TIMEOUT = 0.4


class DriveWatchdog:
    """Stop the robot when control updates stop arriving."""

    def __init__(self, drive: Any, timeout: float = COMMAND_TIMEOUT) -> None:
        self._drive = drive
        self._timeout = timeout
        self._lock = threading.Lock()
        self._last_command = 0.0
        self._active = False
        self._shutdown = threading.Event()
        self._thread = threading.Thread(
            target=self._watch,
            name="motor-watchdog",
            daemon=True,
        )
        self._thread.start()

    def arm(self) -> None:
        with self._lock:
            self._last_command = time.monotonic()
            self._active = True

    def disarm(self) -> None:
        with self._lock:
            self._active = False

    def _watch(self) -> None:
        while not self._shutdown.wait(0.05):
            should_stop = False
            with self._lock:
                if (
                    self._active
                    and time.monotonic() - self._last_command > self._timeout
                ):
                    self._active = False
                    should_stop = True
            if should_stop:
                self._drive.stop()

    def close(self) -> None:
        self._shutdown.set()
        self._thread.join(timeout=1)
        self._drive.stop()


def _number(
    payload: dict[str, Any],
    key: str,
    minimum: float,
    maximum: float,
) -> float:
    value = payload.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{key} must be a number")
    value = float(value)
    if not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(f"{key} must be between {minimum:g} and {maximum:g}")
    return value


def _boolean(payload: dict[str, Any], key: str, default: bool = False) -> bool:
    value = payload.get(key, default)
    if not isinstance(value, bool):
        raise ValueError(f"{key} must be true or false")
    return value


def create_app(
    drive: Any | None = None,
    heading_tracker: Any | None = None,
    *,
    start_watchdog: bool = True,
) -> Flask:
    app = Flask(__name__)
    robot = drive if drive is not None else MecanumDrive()
    watchdog = DriveWatchdog(robot) if start_watchdog else None
    app.extensions["robot_drive"] = robot
    app.extensions["drive_watchdog"] = watchdog
    app.extensions["heading_tracker"] = heading_tracker

    @app.get("/")
    def index() -> str:
        return render_template("index.html")

    @app.post("/api/drive")
    def drive_robot():
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict):
            return jsonify(error="request body must be a JSON object"), 400

        try:
            strafe = _number(payload, "strafe", -1, 1)
            forward = _number(payload, "forward", -1, 1)
            rotation = _number(payload, "rotation", -1, 1)
            max_speed = _number(payload, "maxSpeed", 0, 1)
            field_centric = _boolean(payload, "fieldCentric")
            heading = 0.0
            if field_centric:
                if heading_tracker is None:
                    return jsonify(error="MPU-6050 heading is unavailable"), 503
                heading = heading_tracker.heading
                strafe, forward = field_to_robot(strafe, forward, heading)
            wheels = robot.drive(strafe, forward, rotation, max_speed)
        except ValueError as exc:
            return jsonify(error=str(exc)), 400
        except RuntimeError as exc:
            return jsonify(error=str(exc)), 503

        if watchdog is not None:
            watchdog.arm()
        return jsonify(ok=True, wheels=wheels, heading=heading)

    @app.post("/api/stop")
    def stop_robot():
        if watchdog is not None:
            watchdog.disarm()
        robot.stop()
        return jsonify(ok=True)

    @app.get("/api/status")
    def status():
        return jsonify(
            ok=True,
            imuAvailable=heading_tracker is not None,
            heading=heading_tracker.heading if heading_tracker is not None else None,
        )

    @app.post("/api/heading/reset")
    def reset_heading():
        if heading_tracker is None:
            return jsonify(error="MPU-6050 heading is unavailable"), 503
        if watchdog is not None:
            watchdog.disarm()
        robot.stop()
        heading_tracker.reset()
        return jsonify(ok=True, heading=0.0)

    return app


def main() -> None:
    robot = MecanumDrive()
    heading_tracker = None
    try:
        from imu import MPU6050Heading

        heading_tracker = MPU6050Heading()
        print("Keep the robot still: calibrating the MPU-6050...")
        heading_tracker.calibrate()
        heading_tracker.start()
        print(
            f"MPU-6050 ready at 0x{heading_tracker.address:02X}; heading reset to 0°."
        )
    except (ImportError, OSError) as exc:
        print(f"WARNING: field-centric control unavailable: {exc}")
        if heading_tracker is not None:
            heading_tracker.close()
            heading_tracker = None

    app = create_app(robot, heading_tracker)
    watchdog = app.extensions["drive_watchdog"]

    try:
        app.run(
            host=os.environ.get("ROBOT_HOST", "0.0.0.0"),
            port=int(os.environ.get("ROBOT_PORT", "5000")),
            debug=False,
            threaded=True,
            use_reloader=False,
        )
    finally:
        if watchdog is not None:
            watchdog.close()
        if heading_tracker is not None:
            heading_tracker.close()
        robot.close()


if __name__ == "__main__":
    main()
