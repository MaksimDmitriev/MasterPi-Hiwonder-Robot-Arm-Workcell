import http.client
import json
import threading
import unittest
from http.server import HTTPServer
from unittest.mock import Mock, call, patch

from command_server import APIError, JOINTS, RobotController, make_handler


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
        self.server = HTTPServer(("127.0.0.1", 0), make_handler(self.board))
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
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_startup_does_not_move_arm(self):
        self.board.pwm_servo_set_position.assert_not_called()
        self.sleep.assert_not_called()

    def test_step_moves_only_requested_servo_then_waits(self):
        status, payload = self.request('{"direction":"increase"}')
        self.assertEqual(status, 200)
        self.assertEqual(payload["status"], "sent")
        self.assertEqual(payload["target"]["pulse"], 1530)
        self.assertEqual(self.actions.mock_calls,
                         [call.move(1.5, [[6, 1530]]), call.sleep(1.5)])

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
        with self.assertLogs(level="ERROR"):
            self.assertEqual(self.request('{"direction":"increase"}')[0], 500)
        self.sleep.assert_not_called()
        self.board.pwm_servo_set_position.side_effect = None
        self.assertEqual(self.request('{"direction":"increase"}')[0], 200)

    def test_state_reads_every_joint_and_never_moves(self):
        status, payload = self.request(path="/state", method="GET")
        self.assertEqual(status, 200)
        self.assertEqual(payload["source"], "controller_pwm")
        self.assertEqual(set(payload["joints"]), set(JOINTS))
        expected_angles = {"J1": 90, "J3": -14.76, "J4": 86.4,
                           "J5": 2.61, "J6": -1.8}
        for joint, servo_id in JOINTS.items():
            self.assertEqual(payload["joints"][joint]["pulse"], self.positions[servo_id])
            self.assertEqual(payload["joints"][joint]["angle_degrees"], expected_angles[joint])
        self.positions[6] = 1500
        self.assertEqual(self.request(path="/state", method="GET")[1]["joints"]["J6"]["pulse"], 1500)
        self.board.pwm_servo_set_position.assert_not_called()
        self.sleep.assert_not_called()

    def test_step_each_joint_in_both_directions_from_fresh_readback(self):
        for joint, servo_id in JOINTS.items():
            for direction, delta in (("increase", 50), ("decrease", -50)):
                with self.subTest(joint=joint, direction=direction):
                    self.positions[servo_id] = 1400
                    status, payload = self.request(json.dumps({"direction": direction}),
                                                   "/joints/" + joint + "/step")
                    self.assertEqual(status, 200)
                    self.assertEqual(payload["previous_pulse"], 1400)
                    self.assertEqual(payload["target"]["pulse"], 1400 + delta)
                    self.assertEqual(payload["applied_delta_pulse"], delta)
                    self.assertFalse(payload["limited"])
                    self.board.pwm_servo_set_position.assert_called_with(1.5, [[servo_id, 1400 + delta]])

    def test_steps_clamp_at_limits_and_skip_redundant_moves(self):
        for start, direction, target in ((2480, "increase", 2500),
                                          (520, "decrease", 500),
                                          (2500, "increase", 2500),
                                          (500, "decrease", 500)):
            with self.subTest(start=start):
                self.board.pwm_servo_set_position.reset_mock()
                self.positions[1] = start
                status, payload = self.request(json.dumps({"direction": direction}), "/joints/J1/step")
                self.assertEqual(status, 200)
                self.assertEqual(payload["target"]["pulse"], target)
                self.assertTrue(payload["limited"])
                if start == target:
                    self.assertEqual(payload["status"], "unchanged")
                    self.board.pwm_servo_set_position.assert_not_called()
                else:
                    self.board.pwm_servo_set_position.assert_called_once_with(1.5, [[1, target]])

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
        self.assertEqual(self.request(path="/state", method="GET")[1]["joints"]["J6"]["pulse"], 1480)

    def test_set_angle_decimal_and_limits_for_each_joint(self):
        for joint, servo_id in JOINTS.items():
            for angle, pulse in ((-90, 500), (90, 2500), (0, 1500), (12.5, 1639), (-12.5, 1361)):
                with self.subTest(joint=joint, angle=angle):
                    self.positions[servo_id] = 1400
                    status, payload = self.request(json.dumps({"angle_degrees": angle}),
                                                   "/joints/" + joint + "/angle")
                    self.assertEqual(status, 200)
                    self.assertEqual(payload["requested_angle_degrees"], angle)
                    self.assertEqual(payload["target"]["pulse"], pulse)
                    self.board.pwm_servo_set_position.assert_called_with(1.5, [[servo_id, pulse]])

    def test_invalid_absolute_angles_never_access_controller(self):
        for body in ('null', '[]', '{}', '{"angle_degrees":90.01}',
                     '{"angle_degrees":-90.01}', '{"angle_degrees":true}',
                     '{"angle_degrees":"12.5"}', '{"angle_degrees":NaN}',
                     '{"angle_degrees":Infinity}', '{"angle_degrees":0,"extra":1}'):
            self.assertEqual(self.request(body, "/joints/J6/angle")[0], 400)
        self.assertEqual(self.request('{"angle_degrees":0}', "/joints/J2/angle")[0], 404)
        self.board.pwm_servo_read_position.assert_not_called()
        self.board.pwm_servo_set_position.assert_not_called()

    def test_identical_absolute_target_does_not_repeat_movement(self):
        self.positions[6] = 1500
        status, payload = self.request('{"angle_degrees":0}', "/joints/J6/angle")
        self.assertEqual(status, 200)
        self.assertEqual(payload["status"], "unchanged")
        self.board.pwm_servo_set_position.assert_not_called()

    def test_absolute_angle_requires_valid_readback(self):
        self.board.pwm_servo_read_position.side_effect = lambda servo_id: None
        self.assertEqual(self.request('{"angle_degrees":0}', "/joints/J6/angle")[0], 503)
        self.board.pwm_servo_set_position.assert_not_called()


class ControllerTimeoutTests(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
