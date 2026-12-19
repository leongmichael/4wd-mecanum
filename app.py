#!/usr/bin/env python3
"""Web server for the Raspberry Pi mecanum robot."""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Any

from flask import Flask, jsonify, render_template, request

from robot_client import RobotClient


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
                try:
                    self._drive.stop()
                except RuntimeError:
                    pass

    def close(self) -> None:
        self._shutdown.set()
        self._thread.join(timeout=1)
        try:
            self._drive.stop()
        except RuntimeError:
            pass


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
    *,
    start_watchdog: bool = True,
) -> Flask:
    app = Flask(__name__)
    robot = drive if drive is not None else RobotClient()
    watchdog = DriveWatchdog(robot) if start_watchdog else None
    app.extensions["robot_drive"] = robot
    app.extensions["drive_watchdog"] = watchdog

    @app.route("/", methods=["GET"])
    def index() -> str:
        return render_template("index.html")

    @app.route("/api/drive", methods=["POST"])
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
            result = robot.drive(
                strafe,
                forward,
                rotation,
                max_speed,
                field_centric,
            )
        except ValueError as exc:
            return jsonify(error=str(exc)), 400
        except RuntimeError as exc:
            return jsonify(error=str(exc)), 503

        if watchdog is not None:
            watchdog.arm()
        return jsonify(
            ok=True,
            wheels=result["wheels"],
            heading=result["heading"],
        )

    @app.route("/api/stop", methods=["POST"])
    def stop_robot():
        if watchdog is not None:
            watchdog.disarm()
        try:
            robot.stop()
        except RuntimeError as exc:
            return jsonify(error=str(exc)), 503
        return jsonify(ok=True)

    @app.route("/api/status", methods=["GET"])
    def status():
        try:
            controller_status = robot.status()
        except RuntimeError as exc:
            return jsonify(ok=False, error=str(exc)), 503
        return jsonify(ok=True, **controller_status)

    @app.route("/api/heading/reset", methods=["POST"])
    def reset_heading():
        if watchdog is not None:
            watchdog.disarm()
        try:
            heading = robot.reset_heading()
        except RuntimeError as exc:
            return jsonify(error=str(exc)), 503
        return jsonify(ok=True, heading=heading)

    return app


def main() -> None:
    robot = RobotClient()
    app = create_app(robot)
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
        robot.close()


if __name__ == "__main__":
    main()
