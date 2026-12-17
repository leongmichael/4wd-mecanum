# Raspberry Pi Mecanum Web Controller

This project hosts a touch-friendly controller on the Raspberry Pi. The left
joystick drives forward/backward and strafes left/right. The right joystick
rotates the robot.

![Mecanum web controller](controller.png)

## Wiring

The code uses BCM GPIO numbering:

| Wheel | Motor | Forward | Backward | Enable |
| --- | --- | ---: | ---: | ---: |
| Front right | 1 | GPIO 27 | GPIO 17 | GPIO 18 |
| Rear right | 2 | GPIO 6 | GPIO 5 | GPIO 12 |
| Rear left | 3 | GPIO 26 | GPIO 21 | GPIO 19 |
| Front left | 4 | GPIO 20 | GPIO 16 | GPIO 13 |

### MPU-6050

| MPU-6050 pin | Raspberry Pi connection | Physical pin |
| --- | --- | ---: |
| VCC | 3.3 V | 1 |
| GND | Ground | 6 |
| SDA | GPIO 2 (SDA) | 3 |
| SCL | GPIO 3 (SCL) | 5 |

Leave AD0 low for the default I2C address `0x68`. Other Pi ground pins may be
used instead of physical pin 6.

All Raspberry Pi and motor-controller grounds must be connected together.
Power the motors from an appropriate external supply, not from the Pi GPIO
pins. Remove each L298N enable jumper when its enable input is connected to a
Pi PWM pin.

## Architecture

The Flask web server remains Python, but it no longer accesses GPIO or I2C.
`robot_client.py` sends commands over a local Unix socket to the C++ controller.
The C++ process exclusively owns all motors, mecanum/field-centric math, the
MPU-6050, and the authoritative 400 ms safety watchdog.

## Build and test without a Pi

The mock backend builds on macOS or Linux without GPIO libraries:

```bash
cmake -S . -B build -DROBOT_ENABLE_LGPIO=OFF
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python3 -m unittest discover -s tests -v
```

To preview the complete stack with simulated hardware, use two terminals:

```bash
./build/robot_controller --mock
```

```bash
python3 app.py
```

## Raspberry Pi build

Enable I2C in `raspi-config`, then install a compiler, CMake, Flask, and lgpio.
Package names can differ on custom Raspberry Pi distributions:

```bash
sudo apt update
sudo apt install build-essential cmake liblgpio-dev python3-flask i2c-tools
sudo usermod -aG gpio,i2c "$USER"
cmake -S . -B build -DROBOT_ENABLE_LGPIO=ON
cmake --build build --parallel
```

If `liblgpio-dev` is unavailable, install the C lgpio development library from
your distribution or build lgpio from source, then rerun CMake. Log out and
back in after changing group membership.

Keep the robot stationary while starting the daemon because it takes about two
seconds to calibrate the gyro:

```bash
./build/robot_controller
```

In another terminal:

```bash
python3 app.py
```

On the Raspberry Pi, `./run-robot.sh` starts both programs from one terminal.
Press Ctrl+C to stop the web server and controller together. Do not use this
launcher while either systemd service is active.

Both processes use `/tmp/4wd-mecanum.sock` by default. Override it for both
with the `ROBOT_SOCKET` environment variable. Find the Pi address with
`hostname -I`, then open `http://PI_ADDRESS:5000` from a device on the same
trusted network.

## Start automatically

The example units in `deploy/` use `/home/pi/4wd-mecanum` and the `pi` user.
Edit those values if your installation differs, then install them:

```bash
sudo cp deploy/robot-controller.service deploy/robot-web.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now robot-controller.service robot-web.service
```

Inspect startup errors with:

```bash
journalctl -u robot-controller.service -u robot-web.service -f
```

## Field-centric control

The C++ daemon integrates the MPU-6050 Z-axis gyro. Point the robot in the
direction that should be field-forward, press **Reset heading**, and enable
**Field-centric**. The MPU-6050 has no magnetometer, so heading gradually
drifts and should be reset periodically.

The optional direct Python sensor diagnostic remains available:

```bash
sudo apt install python3-smbus
python3 tests/mpu6050_test.py
```

For hardware validation, raise the wheels, use low PWM commands first, verify
each wheel direction, then test strafe, rotation, watchdog timeout, and field
centric movement. The daemon stops all motors on command timeout, malformed
input, client disconnect, signal, or shutdown.
