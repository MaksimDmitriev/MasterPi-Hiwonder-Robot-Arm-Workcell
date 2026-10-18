import http.client
import json
import threading
import unittest
from http.server import HTTPServer
from unittest.mock import Mock, call, patch

from command_server import make_handler


class CommandServerTests(unittest.TestCase):
    def setUp(self):
        self.board = Mock()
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

    def request(self, body, path="/command"):
        connection = http.client.HTTPConnection(*self.server.server_address,
                                                timeout=5)
        try:
            connection.request("POST", path, body,
                               {"Content-Type": "application/json"})
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_startup_does_not_move_arm(self):
        self.board.pwm_servo_set_position.assert_not_called()
        self.sleep.assert_not_called()

    def test_command_moves_only_base(self):
        status, payload = self.request('{"command":"set_base"}')
        self.assertEqual(status, 200)
        self.assertEqual(payload, {"status": "sent", "servo_id": 6,
                                   "pulse": 1000})
        self.assertEqual(self.actions.mock_calls,
                         [call.move(1.5, [[6, 1000]]), call.sleep(1.5)])

    def test_invalid_requests_do_not_move_arm(self):
        for body in ('bad json', 'null', '[]', '{}',
                     '{"command":"unknown"}',
                     '{"command":"set_base","pulse":2500}', 'x' * 4097):
            with self.subTest(body=body[:80]):
                self.assertEqual(self.request(body)[0], 400)
        self.assertEqual(self.request('{"command":"set_base"}', "/wrong")[0],
                         404)
        self.board.pwm_servo_set_position.assert_not_called()
        self.sleep.assert_not_called()

    def test_sdk_failure_returns_error_and_server_stays_available(self):
        self.board.pwm_servo_set_position.side_effect = RuntimeError("SDK unavailable")
        with self.assertLogs(level="ERROR"):
            self.assertEqual(self.request('{"command":"set_base"}')[0], 500)
        self.sleep.assert_not_called()
        self.board.pwm_servo_set_position.side_effect = None
        self.assertEqual(self.request('{"command":"set_base"}')[0], 200)


if __name__ == "__main__":
    unittest.main()
