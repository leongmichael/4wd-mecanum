import time
import unittest

from app import DriveWatchdog, create_app


class FakeDrive:
    def __init__(self):
        self.commands = []
        self.stop_count = 0
        self.heading = 90.0
        self.imu_available = True

    def drive(self, strafe, forward, rotation, max_speed, field_centric=False):
        self.commands.append(
            (strafe, forward, rotation, max_speed, field_centric)
        )
        return {
            "wheels": {
                "front_right": 0.1,
                "rear_right": 0.2,
                "rear_left": 0.3,
                "front_left": 0.4,
            },
            "heading": self.heading,
            "imuAvailable": self.imu_available,
        }

    def stop(self):
        self.stop_count += 1

    def status(self):
        return {
            "heading": self.heading,
            "imuAvailable": self.imu_available,
            "moving": bool(self.commands),
            "backend": "fake",
        }

    def reset_heading(self):
        if not self.imu_available:
            raise RuntimeError("MPU-6050 heading is unavailable")
        self.stop()
        self.heading = 0.0
        return self.heading


class ApiTests(unittest.TestCase):
    def setUp(self):
        self.drive = FakeDrive()
        self.app = create_app(self.drive, start_watchdog=False)
        self.client = self.app.test_client()

    def test_drive_endpoint_forwards_complete_command(self):
        response = self.client.post(
            "/api/drive",
            json={
                "strafe": 0.25,
                "forward": 0.5,
                "rotation": -0.2,
                "maxSpeed": 0.6,
                "fieldCentric": True,
            },
        )
        self.assertEqual(response.status_code, 200)
        self.assertEqual(
            self.drive.commands,
            [(0.25, 0.5, -0.2, 0.6, True)],
        )
        self.assertEqual(response.get_json()["heading"], 90.0)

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

    def test_status_comes_from_controller(self):
        response = self.client.get("/api/status")
        self.assertEqual(response.status_code, 200)
        self.assertTrue(response.get_json()["imuAvailable"])
        self.assertEqual(response.get_json()["backend"], "fake")

    def test_reset_heading_endpoint(self):
        response = self.client.post("/api/heading/reset")
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.drive.heading, 0.0)
        self.assertEqual(self.drive.stop_count, 1)

    def test_reset_heading_reports_missing_imu(self):
        self.drive.imu_available = False
        response = self.client.post("/api/heading/reset")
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
