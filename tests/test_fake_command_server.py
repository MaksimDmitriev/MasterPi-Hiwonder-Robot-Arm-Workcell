import http.client
import json
import threading
import unittest
from functools import partial
from http.server import HTTPServer
from unittest.mock import patch

from command_server import AUTO_HOME
from fake_command_server import StatusHandler, make_fake_handler


class FakeCommandServerTests(unittest.TestCase):
    def test_every_method_and_path_receive_the_configured_status_and_empty_body(self):
        requests = [
            ("GET", "/state", None),
            ("POST", "/auto", "{}"),
            ("HEAD", "/anything", None),
            ("CUSTOM", "/arbitrary", None),
        ]
        for status in (204, 404, 501):
            handler = partial(StatusHandler, status=status)
            with HTTPServer(("127.0.0.1", 0), handler) as server:
                thread = threading.Thread(target=server.serve_forever)
                thread.start()
                try:
                    for method, path, body in requests:
                        with self.subTest(status=status, method=method, path=path):
                            connection = http.client.HTTPConnection(*server.server_address, timeout=5)
                            try:
                                connection.request(method, path, body)
                                response = connection.getresponse()
                                self.assertEqual((response.status, response.read()), (status, b""))
                            finally:
                                connection.close()
                finally:
                    server.shutdown()
                    thread.join()


class SimulatedRobotTests(unittest.TestCase):
    def setUp(self):
        self.server = HTTPServer(("127.0.0.1", 0), make_fake_handler())
        self.addCleanup(self.server.server_close)
        thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.01})
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path, body=None):
        connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
        try:
            connection.request(method, path, body)
            response = connection.getresponse()
            data = response.read()
            return response.status, json.loads(data) if data else None
        finally:
            connection.close()

    def wait_for_auto(self, status):
        for _ in range(100):
            code, run = self.request("GET", "/auto")
            self.assertEqual(code, 200)
            if run["status"] == status:
                return run
            threading.Event().wait(0.01)
        self.fail(f"Expected Auto status {status}, got {run}")

    @patch("command_server.time.sleep")
    def test_auto_completes_and_returns_virtual_joints_home(self, sleep):
        self.assertEqual(
            self.request("GET", "/auto"),
            (200, {"run_id": None, "status": "idle", "milestone": None}),
        )
        code, accepted = self.request("POST", "/auto")
        self.assertEqual((code, accepted["status"]), (202, "running"))
        completed = self.wait_for_auto("completed")
        self.assertEqual(completed["run_id"], accepted["run_id"])
        self.assertEqual(completed["milestone"], "placed_at_4")
        self.assertEqual(sleep.call_count, 18)
        code, state = self.request("GET", "/state")
        self.assertEqual(code, 200)
        self.assertEqual(state["joints"].keys(), AUTO_HOME.keys())
        for joint, angle in AUTO_HOME.items():
            self.assertAlmostEqual(state["joints"][joint], angle, delta=0.045)

    @patch("fake_command_server.time.sleep")
    def test_xyz_move_waits_and_updates_simulated_state(self, sleep):
        target = {"x": -5.5, "y": 0, "z": 18.25}
        self.assertEqual(
            self.request("POST", "/end-effector/position", json.dumps(target)), (204, None)
        )
        code, state = self.request("GET", "/state")
        self.assertEqual(code, 200)
        self.assertEqual(state["end_effector_position"], target)
        sleep.assert_called_once_with(3.0)

    @patch("command_server.time.sleep")
    def test_stop_finishes_the_current_virtual_move(self, sleep):
        moving = threading.Event()
        release = threading.Event()

        def wait_for_move(duration):
            moving.set()
            release.wait(2)

        sleep.side_effect = wait_for_move
        try:
            code, accepted = self.request("POST", "/auto")
            self.assertEqual(code, 202)
            self.assertTrue(moving.wait(1))
            self.assertEqual(self.request("POST", "/auto")[0], 409)
            self.assertEqual(self.request("POST", "/joints/angles", '{"J6":0}')[0], 409)
            code, stopping = self.request(
                "POST", "/auto/stop", json.dumps({"run_id": accepted["run_id"]})
            )
            self.assertEqual((code, stopping["status"]), (200, "stopping"))
        finally:
            release.set()
        stopped = self.wait_for_auto("stopped")
        self.assertEqual(stopped["run_id"], accepted["run_id"])
        self.assertIsNone(stopped["milestone"])
        sleep.assert_called_once_with(3.0)
