#!/usr/bin/env python3
"""Print all accelerometer, gyroscope, and temperature MPU-6050 readings.

Raspberry Pi I2C wiring:
    SDA -> GPIO 2  (physical pin 3)
    SCL -> GPIO 3  (physical pin 5)
    VCC -> 3.3 V
    GND -> GND
"""

from __future__ import annotations

import math
import time

try:
    from smbus2 import SMBus
except ImportError:
    try:
        from smbus import SMBus
    except ImportError as exc:
        raise SystemExit(
            "Install I2C support with: sudo apt install i2c-tools python3-smbus"
        ) from exc


I2C_BUS = 1
POSSIBLE_ADDRESSES = (0x68, 0x69)

PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B
WHO_AM_I = 0x75

ACCEL_SCALE = 16384.0  # LSB per g at +/-2 g
GYRO_SCALE = 131.0     # LSB per degree/second at +/-250 dps


def signed_16(high: int, low: int) -> int:
    value = (high << 8) | low
    return value - 65536 if value & 0x8000 else value


def find_sensor(bus: SMBus) -> int:
    for address in POSSIBLE_ADDRESSES:
        try:
            identity = bus.read_byte_data(address, WHO_AM_I)
            if identity == 0x68:
                return address
        except OSError:
            pass
    raise SystemExit(
        "MPU-6050 not found at 0x68 or 0x69. "
        "Check wiring, enable I2C, and run: i2cdetect -y 1"
    )


def configure_sensor(bus: SMBus, address: int) -> None:
    bus.write_byte_data(address, PWR_MGMT_1, 0x01)
    bus.write_byte_data(address, SMPLRT_DIV, 0x07)
    bus.write_byte_data(address, CONFIG, 0x03)
    bus.write_byte_data(address, GYRO_CONFIG, 0x00)
    bus.write_byte_data(address, ACCEL_CONFIG, 0x00)
    time.sleep(0.1)


def read_sensor(bus: SMBus, address: int) -> dict[str, float]:
    data = bus.read_i2c_block_data(address, ACCEL_XOUT_H, 14)

    accel_x = signed_16(data[0], data[1]) / ACCEL_SCALE
    accel_y = signed_16(data[2], data[3]) / ACCEL_SCALE
    accel_z = signed_16(data[4], data[5]) / ACCEL_SCALE
    temperature_raw = signed_16(data[6], data[7])
    gyro_x = signed_16(data[8], data[9]) / GYRO_SCALE
    gyro_y = signed_16(data[10], data[11]) / GYRO_SCALE
    gyro_z = signed_16(data[12], data[13]) / GYRO_SCALE

    roll = math.degrees(math.atan2(accel_y, accel_z))
    pitch = math.degrees(
        math.atan2(-accel_x, math.sqrt(accel_y**2 + accel_z**2))
    )

    return {
        "accel_x": accel_x,
        "accel_y": accel_y,
        "accel_z": accel_z,
        "gyro_x": gyro_x,
        "gyro_y": gyro_y,
        "gyro_z": gyro_z,
        "temperature": temperature_raw / 340.0 + 36.53,
        "roll": roll,
        "pitch": pitch,
    }


def main() -> None:
    bus = SMBus(I2C_BUS)
    try:
        address = find_sensor(bus)
        configure_sensor(bus, address)
        print(f"MPU-6050 found at I2C address 0x{address:02X}")
        print("Press Ctrl+C to stop.\n")

        try:
            while True:
                reading = read_sensor(bus, address)
                print(
                    f"Accel (g)  X={reading['accel_x']:+7.3f} "
                    f"Y={reading['accel_y']:+7.3f} "
                    f"Z={reading['accel_z']:+7.3f} | "
                    f"Gyro (deg/s) X={reading['gyro_x']:+8.2f} "
                    f"Y={reading['gyro_y']:+8.2f} "
                    f"Z={reading['gyro_z']:+8.2f} | "
                    f"Temp={reading['temperature']:5.1f} C | "
                    f"Roll={reading['roll']:+7.2f} "
                    f"Pitch={reading['pitch']:+7.2f}"
                )
                time.sleep(0.2)
        except KeyboardInterrupt:
            print("\nStopped.")
    finally:
        close = getattr(bus, "close", None)
        if close is not None:
            close()


if __name__ == "__main__":
    main()
