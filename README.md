# Raspberry Pi 4WD Mecanum Robot

A Raspberry Pi-controlled, four-wheel-drive mecanum robot. This project hosts a web-based controller on the Raspberry Pi. The left joystick drives forward/backward and strafes left/right. The right joystick
rotates the robot.

[Read the full project documentation and writeup.](https://leongmichael.github.io/4wd-mecanum/).


| Robot | Controller |
| --- | --- |
| <img src="docs/assets/robot.png" alt="Robot" height="300"> | <img src="docs/assets/controller.png" alt="Mecanum web controller" height="300"> |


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

The Python Flask application serves the web controller and validates drive
commands. `robot_client.py` communicates with the C++ controller over a local
Unix socket. The C++ process controls the motors and MPU-6050, calculates
mecanum and field-centric drive speeds, and enforces a 400 ms safety watchdog.

## Run the robot

From the project directory on the Pi, run:

```bash
./run-robot.sh
```

The launcher starts the controller and web server together in one terminal.
Keep the robot stationary while the gyro calibrates, and press Ctrl+C to stop
both programs. The launcher will refuse to start if either systemd service is
already active.

Both processes use `/tmp/4wd-mecanum.sock` by default. Override it for both
with the `ROBOT_SOCKET` environment variable. Find the Pi address with
`hostname -I`, then open `http://PI_ADDRESS:5000` from a device on the same
trusted network.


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

## Setup on a Raspberry Pi

Enable I2C with `sudo raspi-config` under **Interface Options**. Install the
build tools and runtime dependencies:

```bash
sudo apt update
sudo apt install build-essential cmake git python3-flask i2c-tools
```

Install the lgpio development library from your distribution when available:

```bash
sudo apt install liblgpio-dev
```

If `liblgpio-dev` is unavailable, build lgpio from its upstream source:

```bash
cd /tmp
git clone --depth 1 --branch v0.2.2 https://github.com/joan2937/lg.git lgpio-src
cd lgpio-src
make
sudo make install
```

Add your user to the GPIO and I2C groups, then log out and back in:

```bash
sudo usermod -aG gpio,i2c "$USER"
```

Build the hardware controller from the project directory:

```bash
cd ~/4wd-mecanum
cmake -S . -B build -DROBOT_ENABLE_LGPIO=ON
cmake --build build --parallel
```

On Raspberry Pi OS Buster, the Raspbian package repository may be unavailable;
the source-build steps above avoid relying on its `liblgpio-dev` package. Do
not disable APT's package signature checks to work around repository errors.


