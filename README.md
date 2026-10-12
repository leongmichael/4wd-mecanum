# Raspberry Pi Mecanum Web Controller

This project hosts a touch-friendly controller on the Raspberry Pi. The left
joystick drives forward/backward and strafes left/right. The right joystick
rotates the robot.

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

## Install and run

On Raspberry Pi OS:

```bash
sudo apt update
sudo apt install python3-flask python3-gpiozero python3-smbus i2c-tools
cd ~/4wd-mecanum
python3 app.py
```

Alternatively, install the Python packages in a virtual environment:

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
python app.py
```

Find the Pi's address:

```bash
hostname -I
```

Connect a phone or computer to the same network and open
`http://PI_ADDRESS:5000`, replacing `PI_ADDRESS` with the address shown above.
The server intentionally listens on the local network and does not provide
authentication, so only run it on a trusted network.

## First test

1. Raise the wheels off the ground.
2. Start with the web speed limit at 10%.
3. Push the movement stick straight up. All wheels should drive the robot's
   forward direction.
4. Test strafe and rotation briefly before putting the robot on the floor.

If one wheel runs backward during the forward test, swap that wheel's forward
and backward pin values in `MOTOR_PINS` in `motor_control.py` (or swap its two
L298N input wires).

The server stops the motors when the controls are released. It also has a
400 ms watchdog that stops the robot if control messages are lost.

## Field-centric control

Connect the MPU-6050 to 3.3 V, ground, SDA on GPIO 2, and SCL on GPIO 3. Enable
I2C in `raspi-config`. When the server starts, keep the robot completely still
for about two seconds while it calibrates the gyro.

Use the **Field-centric** checkbox in the controller to keep joystick
directions fixed relative to the room. Point the robot in the direction you
want to call forward, then press **Reset heading**.

The MPU-6050 has no magnetometer, so its heading gradually drifts. Press
**Reset heading** periodically. You can verify the raw sensor readings with:

```bash
python3 tests/mpu6050_test.py
```
