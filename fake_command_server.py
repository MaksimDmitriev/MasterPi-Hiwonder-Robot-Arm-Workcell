#!/usr/bin/env python3
"""Run the robot HTTP API with simulated movement and no hardware."""

import argparse
import time
from functools import partial
from http.server import BaseHTTPRequestHandler, HTTPServer

from command_server import JOINTS, make_handler


class FakeBoard:
    def __init__(self):
        self.pulses = dict.fromkeys(JOINTS.values(), 1500)

    def pwm_servo_read_position(self, servo_id):
        return self.pulses[servo_id]

    def pwm_servo_set_position(self, duration, positions):
        # The shared controller already waits for the move duration.
        self.pulses.update(positions)


class FakeKinematics:
    def __init__(self, board):
        self.position = {"x": 0.0, "y": 6.0, "z": 18.0}

    def read_position(self, pulses):
        return self.position

    def move_to(self, coordinate, *, move_time_ms):
        time.sleep(move_time_ms / 1000)
        self.position = {"x": coordinate.x, "y": coordinate.y, "z": coordinate.z}


def make_fake_handler():
    return make_handler(FakeBoard(), kinematics_factory=FakeKinematics)


class StatusHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, status, **kwargs):
        self.status = status
        super().__init__(*args, **kwargs)

    def __getattr__(self, name):
        # BaseHTTPRequestHandler dispatches HTTP methods to do_<METHOD>.
        if name.startswith("do_"):
            return self.respond
        raise AttributeError(name)

    def respond(self):
        self.send_response(self.status)
        self.send_header("Connection", "close")
        if self.status not in (204, 304):
            self.send_header("Content-Length", "0")
        self.end_headers()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--status", type=int, help="Return this empty HTTP status for every request")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8001)
    args = parser.parse_args()
    if args.status is None:
        handler = make_fake_handler()
        mode = "simulated robot"
    elif 200 <= args.status <= 599:
        handler = partial(StatusHandler, status=args.status)
        mode = f"HTTP {args.status} for every request"
    else:
        parser.error("--status must be a final HTTP status from 200 to 599")

    with HTTPServer((args.host, args.port), handler) as server:
        print(f"Listening on http://{args.host}:{server.server_port} ({mode})", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
