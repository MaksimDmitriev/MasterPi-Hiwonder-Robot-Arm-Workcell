"""Read controller PWM state and execute HTTP robot commands serially."""

import argparse
import json
import logging
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

from robot_kinematics import ArmCoordinate, UnreachableCoordinateError


MOVE_DURATION_SECONDS = 3.0
MOVE_DURATION_MS = int(MOVE_DURATION_SECONDS * 1000)
STEP_PULSE = 50
MIN_PULSE = 500
MAX_PULSE = 2500
CONTROLLER_TIMEOUT_SECONDS = 5.0
JOINTS = {"J1": 1, "J3": 3, "J4": 4, "J5": 5, "J6": 6}


class APIError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def create_kinematics(board):
    # Load lazily: starting the server and reading state must never move the arm.
    sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/kinematics_sdk")
    from robot_kinematics import MasterPiKinematics

    return MasterPiKinematics(board)


def joint_state(joint, pulse):
    return {
        "servo_id": JOINTS[joint],
        "role": "gripper" if joint == "J1" else "base" if joint == "J6" else "joint",
        "pulse": pulse,
        "angle_degrees": round((pulse - 1500) * 180 / 2000, 2),
    }


class RobotController:
    def __init__(self, board, timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None):
        self.board = board
        self.timeout = timeout
        self.lock = threading.Lock()
        self.deadline = 0
        self.kinematics_factory = kinematics_factory or create_kinematics
        self.kinematics = None

    def execute(self, operation, may_move=False):
        # A stalled SDK call retains this lock. Never queue a movement that could
        # execute later after its HTTP request has already failed.
        if not self.lock.acquire(blocking=False):
            raise APIError(503, "Controller is busy with a previous request")
        self.deadline = time.monotonic() + self.timeout
        done = threading.Event()
        result = {}

        def work():
            try:
                result["value"] = operation()
            except Exception as exc:
                result["error"] = exc
            finally:
                self.lock.release()
                done.set()

        threading.Thread(target=work, daemon=True).start()
        if not done.wait(self.timeout):
            message = "Controller request timed out"
            if may_move:
                message += "; movement may have been sent. Read state before retrying"
            raise APIError(503, message)
        if "error" in result:
            raise result["error"]
        return result["value"]

    def check_deadline(self):
        if time.monotonic() >= self.deadline:
            raise APIError(503, "Controller request timed out")

    def read_pulse(self, joint):
        self.check_deadline()
        try:
            value = self.board.pwm_servo_read_position(JOINTS[joint])
        except Exception as exc:
            raise APIError(503, "Could not read controller position for " + joint) from exc
        # SDK versions may return a scalar or a one-element list/tuple.
        if isinstance(value, (list, tuple)) and len(value) == 1:
            value = value[0]
        if type(value) is not int or not MIN_PULSE <= value <= MAX_PULSE:
            raise APIError(503, "No valid controller position for " + joint)
        return value

    def state(self):
        return {
            "source": "controller_pwm",
            "angle_reference": "1500 PWM = 0 degrees; 500..2500 PWM = -90..90 degrees",
            "joints": {joint: joint_state(joint, self.read_pulse(joint)) for joint in JOINTS},
        }

    def step(self, joint, direction):
        previous = self.read_pulse(joint)
        change = STEP_PULSE if direction == "increase" else -STEP_PULSE
        target = max(MIN_PULSE, min(MAX_PULSE, previous + change))
        if target != previous:
            self.check_deadline()
            self.board.pwm_servo_set_position(
                MOVE_DURATION_SECONDS, [[JOINTS[joint], target]],
            )
            time.sleep(MOVE_DURATION_SECONDS)
        return {
            "status": "sent" if target != previous else "unchanged",
            "joint": joint,
            "direction": direction,
            "previous_pulse": previous,
            "applied_delta_pulse": target - previous,
            "limited": target != previous + change,
            "target": joint_state(joint, target),
        }

    def set_angle(self, joint, angle):
        previous = self.read_pulse(joint)
        target = round(1500 + angle * 2000 / 180)
        if target != previous:
            self.check_deadline()
            self.board.pwm_servo_set_position(
                MOVE_DURATION_SECONDS, [[JOINTS[joint], target]],
            )
            time.sleep(MOVE_DURATION_SECONDS)
        return {
            "status": "sent" if target != previous else "unchanged",
            "joint": joint,
            "requested_angle_degrees": angle,
            "previous_pulse": previous,
            "target": joint_state(joint, target),
        }

    def get_kinematics(self):
        if self.kinematics is None:
            try:
                self.kinematics = self.kinematics_factory(self.board)
            except Exception as exc:
                raise APIError(503, "Could not load MasterPi inverse kinematics") from exc
        self.check_deadline()
        return self.kinematics

    def read_end_effector_position(self):
        kinematics = self.get_kinematics()
        pulses = {servo_id: self.read_pulse(joint) for joint, servo_id in JOINTS.items()
                  if servo_id != 1}
        self.check_deadline()
        try:
            position = kinematics.read_position(pulses)
        except Exception as exc:
            raise APIError(503, "Could not calculate end effector position from controller PWM") from exc
        return {**position, "source": "controller_pwm_fk", "units": "cm"}

    def set_end_effector_position(self, coordinate):
        kinematics = self.get_kinematics()
        try:
            kinematics.move_to(
                ArmCoordinate(coordinate["x"], coordinate["y"], coordinate["z"]),
                move_time_ms=MOVE_DURATION_MS,
            )
        except UnreachableCoordinateError as exc:
            raise APIError(422, "End effector coordinate is unreachable") from exc
        return {
            "status": "sent",
            "target": coordinate,
            "duration_seconds": MOVE_DURATION_SECONDS,
        }


def make_handler(board, controller_timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None):
    controller = RobotController(board, controller_timeout, kinematics_factory)

    class CommandHandler(BaseHTTPRequestHandler):
        timeout = 5

        def respond(self, status, payload):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def read_body(self):
            try:
                if self.headers.get("Transfer-Encoding") is not None:
                    raise ValueError("Transfer-Encoding is not supported")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("Request body must be between 1 and 4096 bytes")
                return json.loads(self.rfile.read(length))
            except (ValueError, UnicodeDecodeError) as exc:
                raise APIError(400, str(exc)) from exc
            except OSError as exc:
                raise APIError(408, "Could not read request body in time") from exc

        def run_operation(self, operation, may_move=False):
            try:
                payload = controller.execute(operation, may_move=may_move)
            except APIError as exc:
                self.respond(exc.status, {"error": str(exc)})
            except Exception:
                logging.exception("Robot request failed")
                message = "Robot request failed"
                if may_move:
                    message += "; movement may have been sent. Read state before retrying"
                self.respond(500, {"error": message})
            else:
                self.respond(200, payload)

        def do_GET(self):
            if self.path == "/state":
                self.run_operation(controller.state)
            elif self.path == "/end-effector/position":
                self.run_operation(controller.read_end_effector_position)
            else:
                self.respond(404, {"error": "Use GET /state or GET /end-effector/position"})

        def do_POST(self):
            parts = self.path.split("/")
            is_step = (len(parts) == 4 and parts[1] == "joints"
                       and parts[2] in JOINTS and parts[3] == "step")
            is_angle = (len(parts) == 4 and parts[1] == "joints"
                        and parts[2] in JOINTS and parts[3] == "angle")
            is_position = self.path == "/end-effector/position"
            if not (is_step or is_angle or is_position):
                self.respond(404, {"error": "Unknown endpoint or joint"})
                return
            try:
                payload = self.read_body()
                if is_step and payload not in ({"direction": "increase"}, {"direction": "decrease"}):
                    raise APIError(400, 'Expected {"direction":"increase"} or {"direction":"decrease"}')
                if is_angle:
                    if not isinstance(payload, dict) or set(payload) != {"angle_degrees"}:
                        raise APIError(400, 'Expected {"angle_degrees": number}')
                    angle = payload["angle_degrees"]
                    if (type(angle) not in (int, float) or not -90 <= angle <= 90
                            or not math.isfinite(angle)):
                        raise APIError(400, "angle_degrees must be a finite number from -90 to 90")
                if is_position:
                    if not isinstance(payload, dict) or set(payload) != {"x", "y", "z"}:
                        raise APIError(400, 'Expected {"x": number, "y": number, "z": number}')
                    for axis in ("x", "y", "z"):
                        value = payload[axis]
                        try:
                            valid = type(value) in (int, float) and math.isfinite(value)
                        except OverflowError:
                            valid = False
                        if not valid:
                            raise APIError(400, axis + " must be a finite number")
            except APIError as exc:
                self.respond(exc.status, {"error": str(exc)})
                return
            if is_position:
                self.run_operation(lambda: controller.set_end_effector_position(payload), may_move=True)
            elif is_angle:
                self.run_operation(lambda: controller.set_angle(parts[2], angle), may_move=True)
            else:
                self.run_operation(lambda: controller.step(parts[2], payload["direction"]), may_move=True)

    return CommandHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()

    sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/common_sdk")
    from common.ros_robot_controller_sdk import Board

    board = Board()
    if not callable(getattr(board, "pwm_servo_read_position", None)):
        parser.error("Installed Board SDK does not support pwm_servo_read_position")
    board.enable_reception()
    # HTTP requests and all SDK reads/movements execute serially.
    with HTTPServer((args.host, args.port), make_handler(board)) as server:
        print("Listening on http://{}:{} (Ctrl+C to stop)".format(
            *server.server_address), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
