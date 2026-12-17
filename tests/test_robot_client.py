import pathlib
import socket
import subprocess
import tempfile
import time
import unittest

from app import create_app
from robot_client import RobotClient


ROOT = pathlib.Path(__file__).resolve().parents[1]
DAEMON = ROOT / "build" / "robot_controller"


@unittest.skipUnless(DAEMON.exists(), "build/robot_controller has not been built")
class RobotClientIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary_directory = tempfile.TemporaryDirectory()
        cls.socket_path = str(
            pathlib.Path(cls.temporary_directory.name) / "controller.sock"
        )
        cls.process = subprocess.Popen(
            [
                str(DAEMON),
                "--mock",
                "--socket",
                cls.socket_path,
                "--watchdog-ms",
                "100",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        deadline = time.monotonic() + 3
        while not pathlib.Path(cls.socket_path).exists():
            if cls.process.poll() is not None:
                stdout, stderr = cls.process.communicate()
                raise RuntimeError(f"daemon exited:\n{stdout}\n{stderr}")
            if time.monotonic() >= deadline:
                cls.process.terminate()
                raise RuntimeError("daemon socket did not appear")
            time.sleep(0.01)

    @classmethod
    def tearDownClass(cls):
        cls.process.terminate()
        cls.process.wait(timeout=3)
        cls.temporary_directory.cleanup()

    def setUp(self):
        self.client = RobotClient(self.socket_path)

    def tearDown(self):
        self.client.close()

    def test_drive_and_status_round_trip(self):
        result = self.client.drive(1, 0, 0, 0.5, False)
        self.assertEqual(result["wheels"]["front_right"], -0.5)
        self.assertEqual(result["wheels"]["rear_right"], 0.5)
        status = self.client.status()
        self.assertTrue(status["moving"])
        self.assertEqual(status["backend"], "mock")

    def test_field_centric_and_reset_heading(self):
        result = self.client.drive(0, 1, 0, 0.5, True)
        self.assertTrue(result["imuAvailable"])
        self.assertEqual(self.client.reset_heading(), 0.0)
        self.assertFalse(self.client.status()["moving"])

    def test_daemon_watchdog_stops_motion(self):
        self.client.drive(0, 1, 0, 1, False)
        time.sleep(0.18)
        self.assertFalse(self.client.status()["moving"])

    def test_malformed_command_returns_error_and_stops(self):
        self.client.close()
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        connection.settimeout(1)
        connection.connect(self.socket_path)
        connection.sendall(b"1 99 DRIVE not-a-number\n")
        response = connection.recv(1024)
        connection.close()
        self.assertIn(b"1 99 ERR", response)

        self.client = RobotClient(self.socket_path)
        self.assertFalse(self.client.status()["moving"])

    def test_disconnect_stops_motion(self):
        self.client.drive(0, 1, 0, 1, False)
        with self.client._lock:
            self.client._disconnect_locked()
        time.sleep(0.05)
        self.assertFalse(self.client.status()["moving"])

    def test_flask_route_reaches_cpp_daemon(self):
        web_client = create_app(
            self.client,
            start_watchdog=False,
        ).test_client()
        response = web_client.post(
            "/api/drive",
            json={
                "strafe": 0,
                "forward": 1,
                "rotation": 0,
                "maxSpeed": 0.25,
                "fieldCentric": False,
            },
        )
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json()["wheels"]["front_right"], 0.25)


if __name__ == "__main__":
    unittest.main()
