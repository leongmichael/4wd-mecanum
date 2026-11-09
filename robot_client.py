"""Thread-safe client for the C++ robot controller daemon."""

from __future__ import annotations

import math
import os
import socket
import threading
from typing import Any


DEFAULT_SOCKET = "/tmp/4wd-mecanum.sock"
MAXIMUM_RESPONSE = 4096


class RobotClient:
    def __init__(
        self,
        socket_path: str | None = None,
        timeout: float = 0.6,
    ) -> None:
        self.socket_path = socket_path or os.environ.get(
            "ROBOT_SOCKET", DEFAULT_SOCKET
        )
        self.timeout = timeout
        self._lock = threading.RLock()
        self._socket: socket.socket | None = None
        self._buffer = b""
        self._next_id = 1

    def _disconnect_locked(self) -> None:
        if self._socket is not None:
            try:
                self._socket.close()
            except OSError:
                pass
        self._socket = None
        self._buffer = b""

    def _connect_locked(self) -> None:
        if self._socket is not None:
            return
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        connection.settimeout(self.timeout)
        try:
            connection.connect(self.socket_path)
        except OSError:
            connection.close()
            raise
        self._socket = connection
        response = self._exchange_locked("HELLO")
        if response[0] != "HELLO":
            raise RuntimeError("controller returned an invalid HELLO response")

    def _readline_locked(self) -> str:
        assert self._socket is not None
        while b"\n" not in self._buffer:
            chunk = self._socket.recv(1024)
            if not chunk:
                raise RuntimeError("controller disconnected")
            self._buffer += chunk
            if len(self._buffer) > MAXIMUM_RESPONSE:
                raise RuntimeError("controller response exceeds 4096 bytes")
        line, self._buffer = self._buffer.split(b"\n", 1)
        return line.decode("utf-8", errors="strict").rstrip("\r")

    def _exchange_locked(self, operation: str, *arguments: Any) -> list[str]:
        assert self._socket is not None
        request_id = self._next_id
        self._next_id += 1
        argument_text = " ".join(str(argument) for argument in arguments)
        line = f"1 {request_id} {operation}"
        if argument_text:
            line += f" {argument_text}"
        self._socket.sendall((line + "\n").encode("ascii"))

        response = self._readline_locked()
        parts = response.split()
        if len(parts) < 4 or parts[0] != "1":
            raise RuntimeError("controller returned a malformed response")
        try:
            response_id = int(parts[1])
        except ValueError as exc:
            raise RuntimeError("controller returned an invalid request ID") from exc
        if response_id != request_id:
            raise RuntimeError("controller response ID does not match request")
        if parts[2] == "ERR":
            raise RuntimeError(" ".join(parts[3:]))
        if parts[2] != "OK":
            raise RuntimeError("controller returned an invalid status")
        return parts[3:]

    def _request(self, operation: str, *arguments: Any) -> list[str]:
        with self._lock:
            try:
                self._connect_locked()
                return self._exchange_locked(operation, *arguments)
            except (OSError, UnicodeError, ValueError, RuntimeError) as exc:
                self._disconnect_locked()
                if isinstance(exc, RuntimeError):
                    raise
                raise RuntimeError(f"controller communication failed: {exc}") from exc

    @staticmethod
    def _finite_float(value: str, name: str) -> float:
        try:
            parsed = float(value)
        except ValueError as exc:
            raise RuntimeError(f"controller returned an invalid {name}") from exc
        if not math.isfinite(parsed):
            raise RuntimeError(f"controller returned a non-finite {name}")
        return parsed

    def drive(
        self,
        strafe: float,
        forward: float,
        rotation: float,
        max_speed: float,
        field_centric: bool = False,
    ) -> dict[str, Any]:
        response = self._request(
            "DRIVE",
            strafe,
            forward,
            rotation,
            max_speed,
            1 if field_centric else 0,
        )
        if len(response) != 7 or response[0] != "DRIVE":
            raise RuntimeError("controller returned an invalid DRIVE response")
        values = [
            self._finite_float(value, "wheel speed") for value in response[1:5]
        ]
        heading = self._finite_float(response[5], "heading")
        if response[6] not in ("0", "1"):
            raise RuntimeError("controller returned an invalid IMU status")
        return {
            "wheels": {
                "front_right": values[0],
                "rear_right": values[1],
                "rear_left": values[2],
                "front_left": values[3],
            },
            "heading": heading,
            "imuAvailable": response[6] == "1",
        }

    def stop(self) -> None:
        response = self._request("STOP")
        if response != ["STOP"]:
            raise RuntimeError("controller returned an invalid STOP response")

    def status(self) -> dict[str, Any]:
        response = self._request("STATUS")
        if len(response) != 5 or response[0] != "STATUS":
            raise RuntimeError("controller returned an invalid STATUS response")
        if response[2] not in ("0", "1") or response[3] not in ("0", "1"):
            raise RuntimeError("controller returned invalid status flags")
        return {
            "heading": self._finite_float(response[1], "heading"),
            "imuAvailable": response[2] == "1",
            "moving": response[3] == "1",
            "backend": response[4],
        }

    def reset_heading(self) -> float:
        response = self._request("RESET_HEADING")
        if len(response) != 2 or response[0] != "RESET_HEADING":
            raise RuntimeError(
                "controller returned an invalid RESET_HEADING response"
            )
        return self._finite_float(response[1], "heading")

    def close(self) -> None:
        try:
            if self._socket is not None:
                self.stop()
        except RuntimeError:
            pass
        with self._lock:
            self._disconnect_locked()
