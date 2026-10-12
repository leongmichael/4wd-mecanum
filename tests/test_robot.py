import time
import unittest

from app import DriveWatchdog, create_app
from motor_control import MecanumDrive, field_to_robot, mix_mecanum


class FakeMotor:
    def __init__(self, **pins):
        self.pins = pins
        self.action = ("stop", 0)
        self.closed = False

    def forward(self, speed):
        self.action = ("forward", speed)

    def backward(self, speed):
        self.action = ("backward", speed)

    def stop(self):
        self.action = ("stop", 0)

    def close(self):
        self.closed = True


class FakeDrive:
    def __init__(self):
        self.commands = []
        self.stop_count = 0

    def drive(self, strafe, forward, rotation, max_speed):
        self.commands.append((strafe, forward, rotation, max_speed))
        return mix_mecanum(strafe, forward, rotation, max_speed)

    def stop(self):
        self.stop_count += 1


class FakeHeading:
    def __init__(self, heading=0.0):
        self.heading = heading

    def reset(self):
        self.heading = 0.0


class MecanumMixTests(unittest.TestCase):
    def test_forward_drives_every_wheel_forward(self):
        speeds = mix_mecanum(0, 1, 0)
        self.assertEqual(set(speeds.values()), {1.0})

    def test_strafe_right_uses_opposite_diagonals(self):
        self.assertEqual(
            mix_mecanum(1, 0, 0),
            {
                "front_right": -1.0,
                "rear_right": 1.0,
                "rear_left": -1.0,
                "front_left": 1.0,
            },
        )

    def test_clockwise_rotation_reverses_right_side(self):
        self.assertEqual(
            mix_mecanum(0, 0, 1),
            {
                "front_right": -1.0,
                "rear_right": -1.0,
                "rear_left": 1.0,
                "front_left": 1.0,
            },
        )

    def test_combined_commands_are_normalized_and_limited(self):
        speeds = mix_mecanum(1, 1, 1, max_speed=0.4)
        self.assertAlmostEqual(max(abs(value) for value in speeds.values()), 0.4)

    def test_field_forward_rotates_with_heading(self):
        strafe, forward = field_to_robot(0, 1, 90)
        self.assertAlmostEqual(strafe, 1.0)
        self.assertAlmostEqual(forward, 0.0, places=7)

    def test_drive_translates_signs_to_motor_calls(self):
        drive = MecanumDrive(motor_factory=FakeMotor)
        drive.drive(strafe=1, forward=0, rotation=0, max_speed=0.5)

        self.assertEqual(
            drive._motors["front_right"].action, ("backward", 0.5)
        )
        self.assertEqual(drive._motors["rear_right"].action, ("forward", 0.5))
        drive.close()
        self.assertTrue(all(motor.closed for motor in drive._motors.values()))


class ApiTests(unittest.TestCase):
    def setUp(self):
        self.drive = FakeDrive()
        self.heading = FakeHeading(90.0)
        self.app = create_app(
            self.drive,
            self.heading,
            start_watchdog=False,
        )
        self.client = self.app.test_client()

    def test_drive_endpoint_accepts_valid_command(self):
        response = self.client.post(
            "/api/drive",
            json={
                "strafe": 0.25,
                "forward": 0.5,
                "rotation": -0.2,
                "maxSpeed": 0.6,
            },
        )
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.drive.commands, [(0.25, 0.5, -0.2, 0.6)])
        self.assertIn("wheels", response.get_json())

    def test_field_centric_command_uses_current_heading(self):
        response = self.client.post(
            "/api/drive",
            json={
                "strafe": 0,
                "forward": 1,
                "rotation": 0,
                "maxSpeed": 0.5,
                "fieldCentric": True,
            },
        )
        self.assertEqual(response.status_code, 200)
        strafe, forward, rotation, speed = self.drive.commands[-1]
        self.assertAlmostEqual(strafe, 1.0)
        self.assertAlmostEqual(forward, 0.0, places=7)
        self.assertEqual((rotation, speed), (0, 0.5))

    def test_drive_endpoint_rejects_missing_or_out_of_range_values(self):
        missing = self.client.post("/api/drive", json={"strafe": 0})
        out_of_range = self.client.post(
            "/api/drive",
            json={
                "strafe": 2,
                "forward": 0,
                "rotation": 0,
                "maxSpeed": 1,
            },
        )
        self.assertEqual(missing.status_code, 400)
        self.assertEqual(out_of_range.status_code, 400)
        self.assertEqual(self.drive.commands, [])

    def test_stop_endpoint_stops_drive(self):
        response = self.client.post("/api/stop")
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.drive.stop_count, 1)

    def test_reset_heading_endpoint(self):
        response = self.client.post("/api/heading/reset")
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.heading.heading, 0.0)
        self.assertEqual(self.drive.stop_count, 1)

    def test_field_centric_requires_imu(self):
        app = create_app(self.drive, start_watchdog=False)
        client = app.test_client()
        response = client.post(
            "/api/drive",
            json={
                "strafe": 0,
                "forward": 1,
                "rotation": 0,
                "maxSpeed": 0.5,
                "fieldCentric": True,
            },
        )
        self.assertEqual(response.status_code, 503)

    def test_home_page_loads(self):
        response = self.client.get("/")
        self.assertEqual(response.status_code, 200)
        self.assertIn(b"Mecanum Drive", response.data)


class WatchdogTests(unittest.TestCase):
    def test_watchdog_stops_after_timeout(self):
        drive = FakeDrive()
        watchdog = DriveWatchdog(drive, timeout=0.05)
        try:
            watchdog.arm()
            time.sleep(0.13)
            self.assertGreaterEqual(drive.stop_count, 1)
        finally:
            watchdog.close()


if __name__ == "__main__":
    unittest.main()
