"""Receive HTTP commands on the robot and execute them one at a time."""

import argparse
import json
import logging
import sys
import time
from http.server import BaseHTTPRequestHandler, HTTPServer


BASE_SERVO_ID = 6
BASE_PULSE = 1000
MOVE_DURATION_SECONDS = 1.5


def make_handler(board):
    class CommandHandler(BaseHTTPRequestHandler):
        # Bound the time a client can hold this single-command server idle.
        timeout = 5

        def respond(self, status, payload):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if self.path != "/command":
                self.respond(404, {"error": "Use POST /command"})
                return

            try:
                if self.headers.get("Transfer-Encoding") is not None:
                    raise ValueError("Transfer-Encoding is not supported")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("Request body must be between 1 and 4096 bytes")
                payload = json.loads(self.rfile.read(length))
            except (ValueError, UnicodeDecodeError) as exc:
                self.respond(400, {"error": str(exc)})
                return
            except OSError:
                self.respond(408, {"error": "Could not read request body in time"})
                return

            if payload != {"command": "set_base"}:
                self.respond(400, {"error": 'Expected {"command": "set_base"}'})
                return

            try:
                board.pwm_servo_set_position(
                    MOVE_DURATION_SECONDS,
                    [[BASE_SERVO_ID, BASE_PULSE]],
                )
                time.sleep(MOVE_DURATION_SECONDS)
            except Exception:
                logging.exception("Base servo command failed")
                self.respond(500, {"error": "Robot command failed"})
                return

            # This acknowledges the SDK call and elapsed move time, not feedback
            # from a position sensor.
            self.respond(200, {"status": "sent", "servo_id": BASE_SERVO_ID,
                               "pulse": BASE_PULSE})

    return CommandHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()

    sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/common_sdk")
    from common.ros_robot_controller_sdk import Board

    # HTTPServer processes commands serially so arm movements cannot overlap.
    with HTTPServer((args.host, args.port), make_handler(Board())) as server:
        print("Listening on http://{}:{} (Ctrl+C to stop)".format(
            *server.server_address), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
