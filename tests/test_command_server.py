import hashlib
import http.client
import json
import shutil
import socket
import ssl
import subprocess
import tempfile
import threading
import unittest
from http.server import HTTPServer, ThreadingHTTPServer
from pathlib import Path
from unittest.mock import Mock, call, patch

from command_server import APIError, HTTPSCommandServer, JOINTS, RobotController, load_token_hashes, make_handler
from robot_kinematics import ArmCoordinate, UnreachableCoordinateError


@unittest.skipUnless(shutil.which("openssl"), "requires OpenSSL to generate a test certificate")
class HTTPSCommandServerTests(unittest.TestCase):
    def test_verified_state_request_after_incomplete_tls_and_plain_http(self):
        with tempfile.TemporaryDirectory() as directory:
            cert = Path(directory) / "robot.crt"
            key = Path(directory) / "robot.key"
            subprocess.run(
                [
                    "openssl", "req", "-new", "-x509", "-nodes",
                    "-newkey", "rsa:2048", "-sha256", "-days", "1",
                    "-subj", "/CN=MasterPi test",
                    "-addext", "subjectAltName=IP:127.0.0.1",
                    "-keyout", str(key), "-out", str(cert),
                ],
                check=True,
                capture_output=True,
            )
            server_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            server_context.load_cert_chain(cert, key)
            client_context = ssl.create_default_context(cafile=cert)
            board = Mock()
            board.pwm_servo_read_position.return_value = 1500
            kinematics = Mock()
            kinematics.read_position.return_value = {"x": 0.0, "y": 6.0, "z": 18.0}
            token = "a" * 64
            handler = make_handler(board, kinematics_factory=lambda _: kinematics,
                                   token_hashes=(hashlib.sha256(token.encode("ascii")).hexdigest(),))

            with HTTPSCommandServer(("127.0.0.1", 0), handler, server_context) as server:
                thread = threading.Thread(target=server.serve_forever)
                thread.start()
                try:
                    with patch("command_server.TLS_HANDSHAKE_TIMEOUT_SECONDS", 0.1):
                        with socket.create_connection(server.server_address, timeout=2) as stalled:
                            self.assertEqual(stalled.recv(1), b"")

                    plain = http.client.HTTPConnection(*server.server_address, timeout=2)
                    try:
                        with self.assertRaises((ConnectionError, http.client.RemoteDisconnected)):
                            plain.request("GET", "/state")
                            plain.getresponse()
                    finally:
                        plain.close()
                    board.pwm_servo_read_position.assert_not_called()

                    secure = http.client.HTTPSConnection(
                        *server.server_address, timeout=2, context=client_context,
                    )
                    try:
                        secure.request("GET", "/state")
                        with secure.getresponse() as response:
                            self.assertEqual(response.status, 401)
                            self.assertEqual(response.getheader("WWW-Authenticate"), "Bearer")
                            response.read()
                        secure.request("POST", "/control/claim", headers={"Authorization": "Bearer " + token})
                        with secure.getresponse() as response:
                            self.assertEqual(response.status, 204)
                            response.read()
                        secure.request("GET", "/state", headers={"Authorization": "Bearer " + token})
                        with secure.getresponse() as response:
                            self.assertEqual(response.status, 200)
                            self.assertIn("joints", json.load(response))
                    finally:
                        secure.close()
                finally:
                    server.shutdown()
                    thread.join()


class ExclusiveControlTests(unittest.TestCase):
    phone_a = "a" * 64
    phone_b = "b" * 64

    def setUp(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "paired-phones.json"
            config.write_text(json.dumps({
                "Phone A": hashlib.sha256(self.phone_a.encode("ascii")).hexdigest(),
                "Phone B": hashlib.sha256(self.phone_b.encode("ascii")).hexdigest(),
            }))
            token_hashes = load_token_hashes(config)
        self.board = Mock()
        self.board.pwm_servo_read_position.return_value = 1500
        kinematics = Mock()
        kinematics.read_position.return_value = {"x": 0, "y": 6, "z": 18}
        handler = make_handler(self.board, kinematics_factory=lambda _: kinematics,
                               token_hashes=token_hashes)
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, token, path="/control/claim", method="POST", body=None):
        headers = {"Content-Type": "application/json"}
        if token is not None:
            headers["Authorization"] = "Bearer " + token
        connection = http.client.HTTPConnection(*self.server.server_address, timeout=3)
        try:
            connection.request(method, path, body, headers)
            response = connection.getresponse()
            payload = response.read()
            return response.status, json.loads(payload) if payload else None
        finally:
            connection.close()

    def test_only_last_claimant_can_read_status_or_send_commands(self):
        self.assertEqual(self.request(None)[0], 401)
        self.assertEqual(self.request("c" * 64)[0], 401)
        self.assertEqual(self.request(self.phone_a, "/auto")[0], 403)
        self.assertEqual(self.request(self.phone_a), (204, None))
        self.assertEqual(self.request(self.phone_b), (204, None))
        for path in ("/joints/J6/step", "/joints/J6/jog", "/joints/angles",
                     "/end-effector/position", "/auto", "/auto/stop"):
            with self.subTest(path=path):
                self.assertEqual(self.request(self.phone_a, path)[0], 403)
        for path in ("/state", "/control", "/auto"):
            with self.subTest(path=path):
                self.assertEqual(self.request(self.phone_a, path, "GET")[0], 403)
        self.board.pwm_servo_read_position.assert_not_called()
        self.assertTrue(self.request(self.phone_b, "/control", "GET")[1]["has_control"])
        self.assertTrue(self.request(self.phone_b, "/state", "GET")[1]["has_control"])
        self.assertEqual(self.request(self.phone_b, "/auto", "GET")[0], 200)
        self.board.pwm_servo_set_position.assert_not_called()
        self.assertEqual(self.request(self.phone_a), (204, None))
        self.assertEqual(self.request(self.phone_b, "/control", "GET")[0], 403)

    def test_takeover_is_rejected_while_motion_is_in_progress(self):
        moving = threading.Event()
        finish = threading.Event()
        self.assertEqual(self.request(self.phone_a)[0], 204)
        responses = []
        command = threading.Thread(target=lambda: responses.append(self.request(
            self.phone_a, "/joints/J6/step", body='{"direction":"increase"}',
        )))
        with patch("command_server.time.sleep", side_effect=lambda _: (moving.set(), finish.wait(3))):
            command.start()
            try:
                self.assertTrue(moving.wait(2))
                self.assertEqual(self.request(self.phone_b), (
                    409, {"error": "Robot is busy. Try connecting again when it stops."},
                ))
            finally:
                finish.set()
                command.join()
        self.assertEqual(responses, [(204, None)])
        self.assertTrue(self.request(self.phone_a, "/state", "GET")[1]["has_control"])
        self.assertEqual(self.request(self.phone_b)[0], 204)

    def test_takeover_is_rejected_while_auto_is_stopping(self):
        finish = threading.Event()
        self.assertEqual(self.request(self.phone_a)[0], 204)
        # Pause the Auto worker outside a movement so the run state is the busy signal.
        with patch("command_server.AutoCycle.run_steps", side_effect=lambda _: finish.wait(3)):
            status, run = self.request(self.phone_a, "/auto")
            try:
                self.assertEqual(status, 202)
                self.assertEqual(self.request(self.phone_b)[0], 409)
                status, run = self.request(self.phone_a, "/auto/stop", body=json.dumps({"run_id": run["run_id"]}))
                self.assertEqual((status, run["status"]), (200, "stopping"))
                self.assertEqual(self.request(self.phone_b)[0], 409)
                self.assertTrue(self.request(self.phone_a, "/control", "GET")[1]["has_control"])
            finally:
                finish.set()

    def test_takeover_is_rejected_between_jog_requests(self):
        jog = {"action": "start", "jog_id": "test-jog", "direction": "increase"}
        self.assertEqual(self.request(self.phone_a)[0], 204)
        try:
            self.assertEqual(self.request(self.phone_a, "/joints/J6/jog", body=json.dumps(jog))[0], 204)
            self.assertEqual(self.request(self.phone_b)[0], 409)
        finally:
            self.request(self.phone_a, "/joints/J6/jog", body='{"action":"stop","jog_id":"test-jog"}')
        self.assertTrue(self.request(self.phone_a, "/state", "GET")[1]["has_control"])


class CommandServerTests(unittest.TestCase):
    def setUp(self):
        self.board = Mock()
        self.positions = {1: 2500, 3: 1336, 4: 2460, 5: 1529, 6: 1480}
        self.board.pwm_servo_read_position.side_effect = self.positions.__getitem__
        sleep_patch = patch("command_server.time.sleep")
        self.sleep = sleep_patch.start()
        self.addCleanup(sleep_patch.stop)
        self.actions = Mock()
        self.actions.attach_mock(self.board.pwm_servo_set_position, "move")
        self.actions.attach_mock(self.sleep, "sleep")
        self.ik = Mock()
        self.ik.read_position.return_value = {"x": 0.0, "y": 6.0, "z": 18.0}
        self.kinematics_factory = Mock(return_value=self.ik)
        self.server = HTTPServer(
            ("127.0.0.1", 0),
            make_handler(self.board, kinematics_factory=self.kinematics_factory),
        )
        self.thread = threading.Thread(target=self.server.serve_forever)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()

    def request(self, body=None, path="/joints/J6/step", method="POST"):
        connection = http.client.HTTPConnection(*self.server.server_address,
                                                timeout=5)
        try:
            connection.request(method, path, body,
                               {"Content-Type": "application/json"})
            response = connection.getresponse()
            data = response.read()
            return response.status, json.loads(data) if data else None
        finally:
            connection.close()

    def wait_for_auto(self, status):
        for _ in range(100):
            code, run = self.request(path="/auto", method="GET")
            self.assertEqual(code, 200)
            if run["status"] == status:
                return run
            threading.Event().wait(0.01)
        self.fail(f"Expected auto status {status}, got {run}")

    def test_auto_runs_the_pick_and_place_cycle_with_a_wait_after_each_move(self):
        self.positions = dict.fromkeys(JOINTS.values(), 1500)
        self.board.pwm_servo_read_position.side_effect = self.positions.__getitem__
        self.board.pwm_servo_set_position.side_effect = lambda duration, positions: self.positions.update(positions)
        milestones = []
        self.sleep.side_effect = lambda duration: milestones.append(self.request(path="/auto", method="GET")[1]["milestone"])
        code, accepted = self.request(path="/auto")
        self.assertEqual((code, accepted["status"], accepted["milestone"]), (202, "running", None))
        run = self.wait_for_auto("completed")
        self.assertEqual((run["run_id"], run["milestone"]), (accepted["run_id"], "placed_at_4"))
        self.assertEqual(list(dict.fromkeys(milestones)),
                         [None, "picked_from_1", "placed_at_3", "picked_from_2", "placed_at_4"])
        expected_moves = [
            [[1, 1856], [3, 1336], [4, 2460], [5, 1529], [6, 1480]],
            [[6, 2167]], [[5, 2085]], [[1, 1633]], [[5, 1529]],
            [[6, 833]], [[5, 2085]], [[1, 1856]], [[5, 1529]],
            [[6, 2500]], [[5, 2085]], [[1, 1633]], [[5, 1529]],
            [[6, 500]], [[5, 2085]], [[1, 1856]], [[5, 1529]], [[6, 1480]],
        ]
        self.assertEqual(self.actions.mock_calls, [
            action for positions in expected_moves for action in (call.move(3.0, positions), call.sleep(3.0))
        ])

    def test_stop_waits_for_the_current_step_and_rejects_competing_movement(self):
        moving = threading.Event()
        release = threading.Event()

        def wait_for_move(duration):
            moving.set()
            release.wait(2)

        self.sleep.side_effect = wait_for_move
        try:
            code, accepted = self.request(path="/auto")
            self.assertEqual(code, 202)
            self.assertTrue(moving.wait(1))
            self.assertEqual(self.request(path="/auto")[0], 409)
            self.assertEqual(self.request('{"J6":0}', "/joints/angles")[0], 409)
            code, run = self.request(json.dumps({"run_id": accepted["run_id"]}), "/auto/stop")
            self.assertEqual((code, run["status"]), (200, "stopping"))
        finally:
            release.set()
        run = self.wait_for_auto("stopped")
        self.assertIsNone(run["milestone"])
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[1, 1856]])

    def test_failed_auto_step_reports_the_error_and_does_not_continue(self):
        self.board.pwm_servo_set_position.side_effect = RuntimeError("SDK unavailable")
        self.assertEqual(self.request(path="/auto")[0], 202)
        run = self.wait_for_auto("failed")
        self.assertIsNone(run["milestone"])
        self.assertIn("Step 1 (Home)", run["error"])
        self.board.pwm_servo_set_position.assert_called_once()

    def test_state_xyz_uses_the_same_pwm_readings_as_joint_angles(self):
        self.request(path="/state", method="GET")
        self.ik.read_position.assert_called_once_with({3: 1336, 4: 2460, 5: 1529, 6: 1480})

    def test_unserializable_state_returns_500_instead_of_closing_connection(self):
        self.ik.read_position.return_value = {"x": object(), "y": 6.0, "z": 18.0}
        status, payload = self.request(path="/state", method="GET")
        self.assertEqual((status, payload), (500, {"error": "Could not serialize robot response"}))
        self.ik.read_position.return_value = {"x": 0.0, "y": 6.0, "z": 18.0}
        self.assertEqual(self.request(path="/state", method="GET")[0], 200)
        self.board.pwm_servo_set_position.assert_not_called()
        self.ik.move_to.assert_not_called()

    def test_nonfinite_state_returns_json_error(self):
        self.ik.read_position.return_value = {"x": float("nan"), "y": 6.0, "z": 18.0}
        self.assertEqual(self.request(path="/state", method="GET"),
                         (500, {"error": "Could not serialize robot response"}))

    def test_read_failure_identifies_the_joint_in_the_response(self):
        self.board.pwm_servo_read_position.side_effect = RuntimeError("serial port disconnected")
        with self.assertLogs("command_server", level="WARNING") as captured:
            self.assertEqual(self.request(path="/state", method="GET"),
                             (503, {"error": "Could not read controller position for J1"}))
        self.assertIn("RuntimeError: serial port disconnected", "\n".join(captured.output))

    def test_http_and_pwm_logs_share_the_same_request_id(self):
        body = '{"direction":"increase"}'
        with self.assertLogs("command_server", level="DEBUG") as captured:
            connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
            try:
                connection.request("POST", "/joints/J5/step", body)
                with connection.getresponse() as response:
                    request_id = response.getheader("X-Request-ID")
                    self.assertEqual(response.status, 204)
                    # Wait for EOF so the request handler has logged its response.
                    self.assertEqual(response.fp.read(), b"")
            finally:
                connection.close()

        self.assertRegex(request_id, r"^[a-f0-9]{12}$")
        started, completed, request, response = captured.records
        self.assertEqual([record.levelname for record in captured.records],
                         ["DEBUG", "DEBUG", "DEBUG", "DEBUG"])
        for record in (started, completed):
            self.assertEqual(record.threadName, f"robot-{request_id}")
        self.assertEqual(started.getMessage(), "PWM read started joint=J5 servo_id=5")
        self.assertRegex(completed.getMessage(),
                         r"^PWM read completed joint=J5 pulse=1529 elapsed_ms=\d+\.\d$")
        self.assertEqual(request.getMessage(),
                         f"HTTP request_id={request_id} 'POST /joints/J5/step HTTP/1.1' body={body!r}")
        self.assertEqual(response.getMessage(),
                         f"HTTP response sent request_id={request_id} status=204 body=None")

    def test_protocol_error_response_is_logged_at_debug(self):
        with self.assertLogs("command_server", level="DEBUG") as captured:
            connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
            try:
                connection.request("PUT", "/state")
                with connection.getresponse() as response:
                    self.assertEqual(response.status, 501)
                    request_id = response.getheader("X-Request-ID")
                    response.fp.read()
            finally:
                connection.close()

        request, response = captured.records
        self.assertEqual(request.levelname, "DEBUG")
        self.assertEqual(response.levelname, "DEBUG")
        self.assertEqual(response.getMessage(),
                         f"HTTP response sent request_id={request_id} status=501")

    def test_responses_explicitly_disable_connection_reuse(self):
        # The handler serves one request per connection (HTTP/1.0). Clients
        # must not pool the acknowledged command socket for immediate readback.
        for method, path, body, expected in (
            ("POST", "/joints/J5/step", '{"direction":"increase"}', 204),
            ("GET", "/state", None, 200),
            ("GET", "/unknown", None, 404),
        ):
            with self.subTest(status=expected):
                connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
                try:
                    connection.request(method, path, body)
                    response = connection.getresponse()
                    response.read()
                    self.assertEqual(response.status, expected)
                    self.assertEqual(response.getheader("Connection"), "close")
                finally:
                    connection.close()

    def test_state_xyz_uses_fresh_pwm_on_each_request(self):
        self.ik.read_position.side_effect = lambda pulses: {"x": pulses[6], "y": 6.0, "z": 18.0}
        self.request(path="/state", method="GET")
        self.positions[6] = 1700
        payload = self.request(path="/state", method="GET")[1]
        self.assertEqual((payload["joints"]["J6"], payload["end_effector_position"]["x"]), (18.0, 1700))

    def test_failed_pwm_read_returns_no_partial_state(self):
        self.board.pwm_servo_read_position.side_effect = lambda servo: None if servo == 4 else self.positions[servo]
        status, payload = self.request(path="/state", method="GET")
        self.assertEqual((status, set(payload)), (503, {"error"}))

    def test_failed_pwm_read_prevents_forward_kinematics(self):
        self.board.pwm_servo_read_position.side_effect = lambda servo: None if servo == 4 else self.positions[servo]
        self.request(path="/state", method="GET")
        self.ik.read_position.assert_not_called()

    def test_invalid_kinematics_returns_no_partial_state(self):
        self.ik.read_position.side_effect = ValueError("invalid calibration")
        status, payload = self.request(path="/state", method="GET")
        self.assertEqual((status, set(payload)), (503, {"error"}))

    def test_missing_kinematics_returns_no_partial_state(self):
        self.kinematics_factory.side_effect = ImportError("SDK missing")
        status, payload = self.request(path="/state", method="GET")
        self.assertEqual((status, set(payload)), (503, {"error"}))

    def test_removed_xyz_get_returns_404(self):
        self.assertEqual(self.request(path="/end-effector/position", method="GET")[0], 404)

    def test_removed_xyz_get_does_not_access_hardware(self):
        self.request(path="/end-effector/position", method="GET")
        self.assertEqual(self.board.mock_calls, [])

    def test_position_endpoint_calls_move_to_with_xyz_and_three_second_duration(self):
        self.request('{"x":-5.5,"y":0,"z":18.25}', "/end-effector/position")
        self.ik.move_to.assert_called_once_with(ArmCoordinate(-5.5, 0, 18.25), move_time_ms=3000)

    def test_position_endpoint_returns_empty_204(self):
        self.assertEqual(self.request('{"x":-5.5,"y":0,"z":18.25}', "/end-effector/position"), (204, None))

    def test_position_endpoint_reuses_the_pwm_controller_board(self):
        self.request('{"x":0,"y":6,"z":18}', "/end-effector/position")
        self.request('{"x":1,"y":6,"z":18}', "/end-effector/position")
        self.kinematics_factory.assert_called_once_with(self.board)

    def test_invalid_coordinates_do_not_load_ik_or_move(self):
        for body in ('null', '[]', '{}', '{"x":0,"y":0}',
                     '{"x":0,"y":0,"z":0,"pitch":0}',
                     '{"x":true,"y":0,"z":0}', '{"x":"1","y":0,"z":0}',
                     '{"x":NaN,"y":0,"z":0}', '{"x":0,"y":Infinity,"z":0}',
                     '{"x":0,"y":0,"z":null}',
                     '{"x":' + '9' * 400 + ',"y":0,"z":0}'):
            with self.subTest(body=body[:80]):
                self.assertEqual(self.request(body, "/end-effector/position")[0], 400)
        self.kinematics_factory.assert_not_called()
        self.ik.move_to.assert_not_called()
        self.sleep.assert_not_called()

    def test_unreachable_position_returns_422_without_wait_or_readback(self):
        self.ik.move_to.side_effect = UnreachableCoordinateError("unreachable")
        status, payload = self.request('{"x":1000,"y":0,"z":0}', "/end-effector/position")
        self.assertEqual(status, 422)
        self.assertIn("unreachable", payload["error"])
        self.sleep.assert_not_called()
        self.board.pwm_servo_read_position.assert_not_called()

    def test_ik_loading_failure_returns_503_and_can_be_retried(self):
        self.kinematics_factory.side_effect = ImportError("SDK missing")
        self.assertEqual(self.request('{"x":0,"y":6,"z":18}', "/end-effector/position")[0], 503)
        self.sleep.assert_not_called()
        self.kinematics_factory.side_effect = None
        self.assertEqual(self.request('{"x":0,"y":6,"z":18}', "/end-effector/position")[0], 204)

    def test_ik_failure_does_not_retry_or_wait(self):
        self.ik.move_to.side_effect = RuntimeError("offline")
        self.assertEqual(self.request('{"x":0,"y":6,"z":18}', "/end-effector/position")[0], 500)
        self.ik.move_to.assert_called_once()
        self.sleep.assert_not_called()

    def test_startup_does_not_move_arm(self):
        self.kinematics_factory.assert_not_called()
        self.board.pwm_servo_set_position.assert_not_called()
        self.sleep.assert_not_called()

    def test_step_moves_only_requested_servo_then_waits(self):
        self.request('{"direction":"increase"}')
        self.assertEqual(self.actions.mock_calls, [call.move(3.0, [[6, 1530]]), call.sleep(3.0)])

    def test_step_returns_empty_204(self):
        self.assertEqual(self.request('{"direction":"increase"}'), (204, None))

    def test_invalid_requests_do_not_move_arm(self):
        for body in ('bad json', 'null', '[]', '{}',
                     '{"direction":"unknown"}',
                     '{"direction":"increase","pulse":2500}', 'x' * 4097):
            with self.subTest(body=body[:80]):
                self.assertEqual(self.request(body)[0], 400)
        self.assertEqual(self.request('{"direction":"increase"}', "/wrong")[0],
                         404)
        self.board.pwm_servo_set_position.assert_not_called()
        self.sleep.assert_not_called()

    def test_removed_command_endpoint_returns_404_without_controller_access(self):
        self.assertEqual(self.request('{"command":"set_base"}', "/command")[0], 404)
        self.board.pwm_servo_read_position.assert_not_called()
        self.board.pwm_servo_set_position.assert_not_called()

    def test_sdk_failure_returns_error_and_server_stays_available(self):
        self.board.pwm_servo_set_position.side_effect = RuntimeError("SDK unavailable")
        self.assertEqual(self.request('{"direction":"increase"}')[0], 500)
        self.sleep.assert_not_called()
        self.board.pwm_servo_set_position.side_effect = None
        self.assertEqual(self.request('{"direction":"increase"}')[0], 204)

    def test_state_returns_angles_and_position_without_diagnostic_metadata(self):
        self.assertEqual(self.request(path="/state", method="GET"), (200, {
            "joints": {"J1": 90.0, "J3": -14.76, "J4": 86.4, "J5": 2.61, "J6": -1.8},
            "end_effector_position": {"x": 0.0, "y": 6.0, "z": 18.0},
        }))

    def test_state_reads_every_joint(self):
        self.request(path="/state", method="GET")
        self.assertEqual(self.board.pwm_servo_read_position.call_args_list,
                         [call(servo) for servo in JOINTS.values()])

    def test_state_uses_fresh_readings(self):
        self.request(path="/state", method="GET")
        self.positions[6] = 1500
        self.assertEqual(self.request(path="/state", method="GET")[1]["joints"]["J6"], 0.0)

    def test_state_never_moves(self):
        self.request(path="/state", method="GET")
        self.board.pwm_servo_set_position.assert_not_called()

    def test_state_never_issues_ik_movement(self):
        self.request(path="/state", method="GET")
        self.ik.move_to.assert_not_called()

    def test_state_never_waits_for_movement(self):
        self.request(path="/state", method="GET")
        self.sleep.assert_not_called()

    def test_step_each_joint_in_both_directions_from_fresh_readback(self):
        expected = []
        for joint, servo_id in JOINTS.items():
            for direction, delta in (("increase", 50), ("decrease", -50)):
                self.positions[servo_id] = 1400
                self.request(json.dumps({"direction": direction}), "/joints/" + joint + "/step")
                expected.append(call(3.0, [[servo_id, 1400 + delta]]))
        self.assertEqual(self.board.pwm_servo_set_position.call_args_list, expected)

    def test_step_near_upper_limit_moves_to_boundary(self):
        self.positions[6] = 2480
        self.request('{"direction":"increase"}')
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[6, 2500]])

    def test_step_near_lower_limit_moves_to_boundary(self):
        self.positions[6] = 520
        self.request('{"direction":"decrease"}')
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[6, 500]])

    def test_jog_acknowledges_start_and_holds_the_intermediate_pulse_on_release(self):
        self.positions[6] = 1500
        path = "/joints/J6/jog"
        with patch.object(RobotController, "schedule_jog_check"):
            self.assertEqual(self.request('{"action":"start","jog_id":"active","direction":"increase"}', path),
                             (204, None))
            self.assertEqual(self.request('{"direction":"decrease"}')[0], 409)
            self.assertEqual(self.request(path="/auto")[0], 409)
            self.assertEqual(self.request('{"action":"stop","jog_id":"stale"}', path)[0], 409)
            self.assertEqual(self.request('{"action":"keepalive","jog_id":"active"}', path), (204, None))
            self.positions[6] = 1750
            stop = '{"action":"stop","jog_id":"active"}'
            self.assertEqual(self.request(stop, path), (204, None))
            self.assertEqual(self.request(stop, path), (204, None))
        self.assertEqual(self.actions.mock_calls, [
            call.move(4.0, [[6, 2500]]), call.move(0.1, [[6, 1750]]),
        ])
        self.assertEqual(self.request(path="/state", method="GET")[0], 200)

    def test_jog_watchdog_holds_without_release_or_keepalive(self):
        controller = RobotController(self.board)
        self.positions[6] = 1500
        with patch.object(controller, "schedule_jog_check") as schedule:
            with patch("command_server.time.monotonic", return_value=10.0):
                controller.execute(lambda: controller.start_jog("J6", "jog", "decrease"), allow_jog=True)
            jog, delay = schedule.call_args.args
            self.assertEqual(delay, 1.0)
            with patch("command_server.time.monotonic", return_value=10.75):
                controller.execute(lambda: controller.refresh_jog("J6", "jog"), allow_jog=True)
            with patch("command_server.time.monotonic", return_value=11.0):
                controller.check_jog_lease(jog)
            self.assertEqual(schedule.call_args.args, (jog, 0.75))
            self.positions[6] = 1062
            with patch("command_server.time.monotonic", return_value=11.75):
                controller.check_jog_lease(jog)
            self.assertIsNone(controller.jog)
            controller.check_jog_lease(jog)
        self.assertEqual(self.actions.mock_calls, [
            call.move(4.0, [[6, 500]]), call.move(0.1, [[6, 1062]]),
        ])

    def test_step_near_limit_still_returns_empty_204(self):
        self.positions[6] = 2480
        self.assertEqual(self.request('{"direction":"increase"}'), (204, None))

    def test_increase_at_upper_limit_returns_conflict(self):
        self.positions[6] = 2500
        self.assertEqual(self.request('{"direction":"increase"}'),
                         (409, {"error": "Joint angle limit reached"}))

    def test_decrease_at_lower_limit_returns_conflict(self):
        self.positions[6] = 500
        self.assertEqual(self.request('{"direction":"decrease"}'),
                         (409, {"error": "Joint angle limit reached"}))

    def test_outward_steps_at_limits_never_dispatch_movement(self):
        self.positions[6] = 2500
        self.request('{"direction":"increase"}')
        self.positions[6] = 500
        self.request('{"direction":"decrease"}')
        self.board.pwm_servo_set_position.assert_not_called()

    def test_outward_steps_at_limits_never_wait(self):
        self.positions[6] = 2500
        self.request('{"direction":"increase"}')
        self.positions[6] = 500
        self.request('{"direction":"decrease"}')
        self.sleep.assert_not_called()

    def test_step_can_move_inward_from_upper_limit(self):
        self.positions[6] = 2500
        self.request('{"direction":"decrease"}')
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[6, 2450]])

    def test_step_can_move_inward_from_lower_limit(self):
        self.positions[6] = 500
        self.request('{"direction":"increase"}')
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[6, 550]])

    def test_invalid_steps_do_not_read_or_move(self):
        for body in ('null', '[]', '{}', '{"direction":"up"}',
                     '{"direction":"increase","step":100}'):
            self.assertEqual(self.request(body, "/joints/J6/step")[0], 400)
        self.assertEqual(self.request('{"direction":"increase"}', "/joints/J2/step")[0], 404)
        self.assertEqual(self.request(path="/wrong", method="GET")[0], 404)
        self.board.pwm_servo_read_position.assert_not_called()
        self.board.pwm_servo_set_position.assert_not_called()

    def test_missing_invalid_or_failed_readback_never_moves(self):
        self.board.pwm_servo_read_position.side_effect = None
        for value in (None, [], [None], True, 499, 2501, "1500", [1, 1500]):
            with self.subTest(value=value):
                self.board.pwm_servo_read_position.return_value = value
                self.assertEqual(self.request(path="/state", method="GET")[0], 503)
                self.assertEqual(self.request('{"direction":"increase"}', "/joints/J6/step")[0], 503)
        self.board.pwm_servo_read_position.side_effect = RuntimeError("offline")
        self.assertEqual(self.request(path="/state", method="GET")[0], 503)
        self.board.pwm_servo_set_position.assert_not_called()

    def test_single_element_sdk_results(self):
        self.board.pwm_servo_read_position.side_effect = lambda servo_id: [self.positions[servo_id]]
        self.assertEqual(self.request(path="/state", method="GET")[1]["joints"]["J6"], -1.8)

    def test_one_joint_returns_empty_204(self):
        self.assertEqual(self.request('{"J6":12.5}', "/joints/angles"), (204, None))

    def test_partial_batch_is_one_sdk_call(self):
        self.request('{"J1":12.5,"J3":-12.5}', "/joints/angles")
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[1, 1639], [3, 1361]])

    def test_all_five_targets_are_dispatched_together(self):
        self.request('{"J1":0,"J3":0,"J4":0,"J5":0,"J6":0}', "/joints/angles")
        self.board.pwm_servo_set_position.assert_called_once_with(
            3.0, [[1, 1500], [3, 1500], [4, 1500], [5, 1500], [6, 1500]])

    def test_both_angle_limits_are_converted_on_robot(self):
        self.positions[1] = 1500
        self.request('{"J1":-90,"J6":90}', "/joints/angles")
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[1, 500], [6, 2500]])

    def test_reads_all_requested_joints_before_dispatch(self):
        self.actions.attach_mock(self.board.pwm_servo_read_position, "read")
        self.request('{"J1":0,"J3":0}', "/joints/angles")
        self.assertEqual(self.actions.mock_calls, [call.read(1), call.read(3),
                         call.move(3.0, [[1, 1500], [3, 1500]]), call.sleep(3.0)])

    def test_batch_waits_once(self):
        self.request('{"J1":0,"J3":0,"J6":0}', "/joints/angles")
        self.sleep.assert_called_once_with(3.0)

    def test_unchanged_batch_still_returns_empty_204(self):
        self.positions[6] = 1500
        self.assertEqual(self.request('{"J6":0}', "/joints/angles"), (204, None))

    def test_unchanged_batch_does_not_move(self):
        self.positions[6] = 1500
        self.request('{"J6":0}', "/joints/angles")
        self.board.pwm_servo_set_position.assert_not_called()

    def test_unchanged_batch_does_not_wait(self):
        self.positions[6] = 1500
        self.request('{"J6":0}', "/joints/angles")
        self.sleep.assert_not_called()

    def test_only_changed_targets_are_dispatched(self):
        self.positions[6] = 1500
        self.request('{"J1":0,"J6":0}', "/joints/angles")
        self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[1, 1500]])

    def test_invalid_batch_never_accesses_hardware(self):
        self.request('{"J1":0,"J6":91}', "/joints/angles")
        self.assertEqual(self.board.mock_calls, [])

    def test_unknown_joint_never_accesses_hardware(self):
        self.request('{"J1":0,"J2":0}', "/joints/angles")
        self.assertEqual(self.board.mock_calls, [])

    def test_failed_second_read_returns_503(self):
        self.board.pwm_servo_read_position.side_effect = [1500, None]
        self.assertEqual(self.request('{"J1":90,"J6":90}', "/joints/angles")[0], 503)

    def test_failed_second_read_prevents_entire_batch(self):
        self.board.pwm_servo_read_position.side_effect = [1500, None]
        self.request('{"J1":90,"J6":90}', "/joints/angles")
        self.board.pwm_servo_set_position.assert_not_called()

    def test_old_single_joint_endpoint_is_removed(self):
        self.assertEqual(self.request('{"angle_degrees":0}', "/joints/J6/angle")[0], 404)

    def test_rejects_malformed_batch(self):
        self.assertEqual(self.request('bad json', "/joints/angles")[0], 400)

    def test_rejects_null_batch(self):
        self.assertEqual(self.request('null', "/joints/angles")[0], 400)

    def test_rejects_list_batch(self):
        self.assertEqual(self.request('[]', "/joints/angles")[0], 400)

    def test_rejects_empty_batch(self):
        self.assertEqual(self.request('{}', "/joints/angles")[0], 400)

    def test_rejects_unknown_joint_batch(self):
        self.assertEqual(self.request('{"J2":0}', "/joints/angles")[0], 400)

    def test_rejects_above_limit_batch(self):
        self.assertEqual(self.request('{"J6":90.01}', "/joints/angles")[0], 400)

    def test_rejects_below_limit_batch(self):
        self.assertEqual(self.request('{"J6":-90.01}', "/joints/angles")[0], 400)

    def test_rejects_boolean_batch(self):
        self.assertEqual(self.request('{"J6":true}', "/joints/angles")[0], 400)

    def test_rejects_string_batch(self):
        self.assertEqual(self.request('{"J6":"12.5"}', "/joints/angles")[0], 400)

    def test_rejects_nan_batch(self):
        self.assertEqual(self.request('{"J6":NaN}', "/joints/angles")[0], 400)

    def test_rejects_infinity_batch(self):
        self.assertEqual(self.request('{"J6":Infinity}', "/joints/angles")[0], 400)

    def test_rejects_null_angle_batch(self):
        self.assertEqual(self.request('{"J6":null}', "/joints/angles")[0], 400)

    def test_rejects_legacy_shape_batch(self):
        self.assertEqual(self.request('{"angle_degrees":0}', "/joints/angles")[0], 400)

    def test_rejects_invalid_second_joint_batch(self):
        self.assertEqual(self.request('{"J1":0,"J3":91}', "/joints/angles")[0], 400)

    def test_rejects_huge_integer_batch(self):
        self.assertEqual(self.request('{"J6":9999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999999}', "/joints/angles")[0], 400)



class ControllerTimeoutTests(unittest.TestCase):
    def test_delayed_ik_loading_cannot_trigger_late_movement(self):
        ik = Mock()
        release_load = threading.Event()
        entered_load = threading.Event()

        def load(board):
            entered_load.set()
            release_load.wait(2)
            return ik

        controller = RobotController(Mock(), timeout=0.05, kinematics_factory=load)
        try:
            with self.assertRaisesRegex(APIError, "timed out"):
                controller.execute(
                    lambda: controller.set_end_effector_position({"x": 0, "y": 6, "z": 18}),
                    may_move=True,
                )
            self.assertTrue(entered_load.is_set())
            with self.assertRaisesRegex(APIError, "busy"):
                controller.execute(controller.state)
        finally:
            release_load.set()
        self.assertTrue(controller.lock.acquire(timeout=1))
        controller.lock.release()
        ik.move_to.assert_not_called()

    def test_delayed_read_cannot_trigger_late_movement_or_overlap(self):
        board = Mock()
        release_read = threading.Event()
        entered_read = threading.Event()
        finished_read = threading.Event()

        def read(servo_id):
            entered_read.set()
            release_read.wait(2)
            finished_read.set()
            return 1500

        board.pwm_servo_read_position.side_effect = read
        controller = RobotController(board, timeout=0.05)
        try:
            with self.assertRaisesRegex(APIError, "timed out"):
                controller.execute(lambda: controller.step("J6", "increase"), may_move=True)
            self.assertTrue(entered_read.is_set())
            with self.assertRaisesRegex(APIError, "busy"):
                controller.execute(lambda: controller.step("J6", "decrease"), may_move=True)
        finally:
            release_read.set()
        self.assertTrue(finished_read.wait(1))
        # Wait for the worker to finish its post-read deadline check.
        self.assertTrue(controller.lock.acquire(timeout=1))
        controller.lock.release()
        board.pwm_servo_set_position.assert_not_called()

    def test_batch_does_not_dispatch_after_timed_out_read(self):
        board = Mock()
        release = threading.Event()
        board.pwm_servo_read_position.side_effect = lambda servo: (release.wait(2), 1500)[1]
        controller = RobotController(board, timeout=0.03)
        try:
            controller.execute(lambda: controller.set_angles({"J1": 90, "J6": 90}), may_move=True)
        except APIError:
            pass
        finally:
            release.set()
        if not controller.lock.acquire(timeout=2):
            raise RuntimeError("Controller worker did not finish")
        controller.lock.release()
        board.pwm_servo_set_position.assert_not_called()

    def test_blocked_batch_retains_exclusive_controller_access(self):
        board = Mock()
        release = threading.Event()
        board.pwm_servo_read_position.side_effect = lambda servo: (release.wait(2), 1500)[1]
        controller = RobotController(board, timeout=0.03)
        try:
            try:
                controller.execute(lambda: controller.set_angles({"J6": 90}), may_move=True)
            except APIError:
                pass
            with self.assertRaisesRegex(APIError, "busy"):
                controller.execute(controller.state)
        finally:
            release.set()
            if controller.lock.acquire(timeout=2):
                controller.lock.release()

    def test_timed_out_state_read_never_runs_forward_kinematics(self):
        board = Mock()
        ik = Mock()
        release = threading.Event()
        board.pwm_servo_read_position.side_effect = lambda servo: (release.wait(2), 1500)[1]
        controller = RobotController(board, timeout=0.03, kinematics_factory=lambda _: ik)
        try:
            controller.execute(controller.state)
        except APIError:
            pass
        finally:
            release.set()
        if not controller.lock.acquire(timeout=2):
            raise RuntimeError("Controller worker did not finish")
        controller.lock.release()
        ik.read_position.assert_not_called()

    def test_blocked_combined_read_excludes_movement(self):
        board = Mock()
        release = threading.Event()
        board.pwm_servo_read_position.side_effect = lambda servo: (release.wait(2), 1500)[1]
        controller = RobotController(board, timeout=0.03, kinematics_factory=lambda _: Mock())
        try:
            try:
                controller.execute(controller.state)
            except APIError:
                pass
            with self.assertRaisesRegex(APIError, "busy"):
                controller.execute(lambda: controller.set_angles({"J6": 90}), may_move=True)
        finally:
            release.set()
            if controller.lock.acquire(timeout=2):
                controller.lock.release()




if __name__ == "__main__":
    unittest.main()
