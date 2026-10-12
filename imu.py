"""MPU-6050 heading estimation for field-centric driving."""

from __future__ import annotations

import threading
import time
from typing import Any

try:
    from smbus2 import SMBus
except ImportError:
    from smbus import SMBus


I2C_BUS = 1
ADDRESSES = (0x68, 0x69)
PWR_MGMT_1 = 0x6B
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
GYRO_ZOUT_H = 0x47
WHO_AM_I = 0x75
GYRO_SCALE = 131.0


def _signed_16(high: int, low: int) -> int:
    value = (high << 8) | low
    return value - 65536 if value & 0x8000 else value


class MPU6050Heading:
    """Integrate the Z-axis gyro into a resettable heading in degrees."""

    def __init__(self, bus_number: int = I2C_BUS) -> None:
        self._bus: Any = SMBus(bus_number)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._heading = 0.0
        self._gyro_bias = 0.0
        self._thread: threading.Thread | None = None
        self._address = self._find_address()

        self._bus.write_byte_data(self._address, PWR_MGMT_1, 0x01)
        self._bus.write_byte_data(self._address, CONFIG, 0x03)
        self._bus.write_byte_data(self._address, GYRO_CONFIG, 0x00)
        time.sleep(0.1)

    def _find_address(self) -> int:
        for address in ADDRESSES:
            try:
                if self._bus.read_byte_data(address, WHO_AM_I) == 0x68:
                    return address
            except OSError:
                pass
        self.close()
        raise OSError("MPU-6050 not found at I2C address 0x68 or 0x69")

    def _read_gyro_z(self) -> float:
        data = self._bus.read_i2c_block_data(self._address, GYRO_ZOUT_H, 2)
        return _signed_16(data[0], data[1]) / GYRO_SCALE

    def calibrate(self, samples: int = 400, interval: float = 0.005) -> None:
        """Measure stationary gyro bias. The robot must not move."""
        total = 0.0
        for _ in range(samples):
            total += self._read_gyro_z()
            time.sleep(interval)
        with self._lock:
            self._gyro_bias = total / samples
            self._heading = 0.0

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._update_loop,
            name="mpu6050-heading",
            daemon=True,
        )
        self._thread.start()

    def _update_loop(self) -> None:
        previous_time = time.monotonic()
        while not self._stop_event.wait(0.01):
            try:
                rate = self._read_gyro_z()
            except OSError:
                previous_time = time.monotonic()
                continue

            now = time.monotonic()
            elapsed = now - previous_time
            previous_time = now
            with self._lock:
                self._heading += (rate - self._gyro_bias) * elapsed
                self._heading = (self._heading + 180.0) % 360.0 - 180.0

    @property
    def heading(self) -> float:
        with self._lock:
            return self._heading

    @property
    def address(self) -> int:
        return self._address

    def reset(self) -> None:
        with self._lock:
            self._heading = 0.0

    def close(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1)
        close = getattr(self._bus, "close", None)
        if close is not None:
            close()
