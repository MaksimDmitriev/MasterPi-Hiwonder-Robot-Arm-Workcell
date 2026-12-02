"""Read controller PWM state and execute HTTPS robot commands serially."""

import argparse
import json
import logging
import math
import ssl
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import NamedTuple, Optional

from robot_kinematics import ArmCoordinate, UnreachableCoordinateError


MOVE_DURATION_SECONDS = 3.0
MOVE_DURATION_MS = int(MOVE_DURATION_SECONDS * 1000)
STEP_PULSE = 50
MIN_PULSE = 500
MAX_PULSE = 2500
CONTROLLER_TIMEOUT_SECONDS = 5.0
TLS_HANDSHAKE_TIMEOUT_SECONDS = 5.0
JOINTS = {"J1": 1, "J3": 3, "J4": 4, "J5": 5, "J6": 6}
LOGGER = logging.getLogger(__name__)


class AutoStep(NamedTuple):
    name: str
    angles: dict
    milestone: Optional[str] = None


AUTO_HOME = {"J1": 32, "J3": -14.76, "J4": 86.4, "J5": 2.61, "J6": -1.8}
AUTO_STEPS = (
    AutoStep("Home", AUTO_HOME),
    AutoStep("Turn to position 1", {"J6": 60}),
    AutoStep("Lower at position 1", {"J5": 52.61}),
    AutoStep("Close gripper at position 1", {"J1": 12}, milestone="picked_from_1"),
    AutoStep("Lift from position 1", {"J5": 2.61}),
    AutoStep("Turn to position 3", {"J6": -60}),
    AutoStep("Lower at position 3", {"J5": 52.61}),
    AutoStep("Open gripper at position 3", {"J1": 32}, milestone="placed_at_3"),
    AutoStep("Lift from position 3", {"J5": 2.61}),
    AutoStep("Turn to position 2", {"J6": 90}),
    AutoStep("Lower at position 2", {"J5": 52.61}),
    AutoStep("Close gripper at position 2", {"J1": 12}, milestone="picked_from_2"),
    AutoStep("Lift from position 2", {"J5": 2.61}),
    AutoStep("Turn to position 4", {"J6": -90}),
    AutoStep("Lower at position 4", {"J5": 52.61}),
    AutoStep("Open gripper at position 4", {"J1": 32}, milestone="placed_at_4"),
    AutoStep("Lift from position 4", {"J5": 2.61}),
    AutoStep("Return home", AUTO_HOME),
)
AUTO_ACTIVE = ("running", "stopping")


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

    def execute(self, operation, may_move=False, request_id="local"):
        # A stalled SDK call retains this lock. Never queue a movement that could
        # execute later after its HTTP request has already failed.
        if not self.lock.acquire(blocking=False):
            LOGGER.warning("Controller busy request_id=%s may_move=%s", request_id, may_move)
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

        threading.Thread(target=work, daemon=True, name="robot-" + request_id).start()
        if not done.wait(self.timeout):
            LOGGER.error("Controller timeout request_id=%s timeout_seconds=%s may_move=%s; "
                         "worker retains lock until SDK call finishes",
                         request_id, self.timeout, may_move)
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
        started = time.monotonic()
        LOGGER.debug("PWM read started joint=%s servo_id=%s", joint, JOINTS[joint])
        try:
            value = self.board.pwm_servo_read_position(JOINTS[joint])
        except Exception as exc:
            raise APIError(503, "Could not read controller position for " + joint) from exc
        # SDK versions may return a scalar or a one-element list/tuple.
        if isinstance(value, (list, tuple)) and len(value) == 1:
            value = value[0]
        if type(value) is not int or not MIN_PULSE <= value <= MAX_PULSE:
            raise APIError(503, "No valid controller position for " + joint)
        LOGGER.debug("PWM read completed joint=%s pulse=%s elapsed_ms=%.1f",
                     joint, value, (time.monotonic() - started) * 1000)
        return value

    def state(self):
        kinematics = self.get_kinematics()
        pulses = {joint: self.read_pulse(joint) for joint in JOINTS}
        self.check_deadline()
        try:
            position = kinematics.read_position(
                {JOINTS[joint]: pulse for joint, pulse in pulses.items() if joint != "J1"}
            )
        except Exception as exc:
            raise APIError(503, "Could not calculate end effector position from controller PWM") from exc
        self.check_deadline()
        return {
            "joints": {joint: joint_state(joint, pulse)["angle_degrees"]
                       for joint, pulse in pulses.items()},
            "end_effector_position": position,
        }

    def step(self, joint, direction):
        previous = self.read_pulse(joint)
        self.check_deadline()
        change = STEP_PULSE if direction == "increase" else -STEP_PULSE
        target = max(MIN_PULSE, min(MAX_PULSE, previous + change))
        if target == previous:
            raise APIError(409, "Joint angle limit reached")
        self.check_deadline()
        self.board.pwm_servo_set_position(
            MOVE_DURATION_SECONDS, [[JOINTS[joint], target]],
        )
        time.sleep(MOVE_DURATION_SECONDS)

    def set_angles(self, angles):
        positions = []
        for joint, angle in angles.items():
            previous = self.read_pulse(joint)
            target = round(1500 + angle * 2000 / 180)
            if target != previous:
                positions.append([JOINTS[joint], target])
        # A blocked read may finish after execute() has returned a timeout.
        self.check_deadline()
        if positions:
            self.board.pwm_servo_set_position(MOVE_DURATION_SECONDS, positions)
            time.sleep(MOVE_DURATION_SECONDS)

    def get_kinematics(self):
        if self.kinematics is None:
            try:
                self.kinematics = self.kinematics_factory(self.board)
            except Exception as exc:
                raise APIError(503, "Could not load MasterPi inverse kinematics") from exc
        self.check_deadline()
        return self.kinematics

    def set_end_effector_position(self, coordinate):
        kinematics = self.get_kinematics()
        try:
            kinematics.move_to(
                ArmCoordinate(coordinate["x"], coordinate["y"], coordinate["z"]),
                move_time_ms=MOVE_DURATION_MS,
            )
        except UnreachableCoordinateError as exc:
            raise APIError(422, "End effector coordinate is unreachable") from exc



class AutoCycle:
    def __init__(self, controller):
        self.controller = controller
        self.lock = threading.Lock()
        self.run = {"run_id": None, "status": "idle", "milestone": None}

    def status(self):
        with self.lock:
            return self.run.copy()

    def start(self, request_id):
        with self.lock:
            if self.run["status"] in AUTO_ACTIVE:
                raise APIError(409, "Auto mode is already running")
            if self.controller.lock.locked():
                raise APIError(503, "Controller is busy with a previous request")
            self.run = {"run_id": request_id, "status": "running", "milestone": None}
            threading.Thread(target=self.run_steps, args=(request_id,), daemon=True,
                             name="auto-" + request_id).start()
            return self.run.copy()

    def stop(self, run_id):
        with self.lock:
            if self.run["run_id"] != run_id:
                raise APIError(409, "Auto run is no longer current")
            if self.run["status"] == "running":
                self.run["status"] = "stopping"
            return self.run.copy()

    def run_steps(self, request_id):
        for step, (name, angles, milestone) in enumerate(AUTO_STEPS, start=1):
            with self.lock:
                if self.run["status"] == "stopping":
                    self.run["status"] = "stopped"
                    return
            try:
                self.controller.execute(lambda: self.controller.set_angles(angles), may_move=True,
                                        request_id=f"{request_id}-{step}")
            except Exception as exc:
                LOGGER.exception("Auto run_id=%s failed at step=%d name=%s", request_id, step, name)
                detail = str(exc) if isinstance(exc, APIError) else "Controller movement failed"
                with self.lock:
                    self.run.update(status="failed", error=f"Step {step} ({name}): {detail}")
                return
            if milestone is not None:
                with self.lock:
                    self.run["milestone"] = milestone
        with self.lock:
            self.run["status"] = "completed"


def make_handler(board, controller_timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None):
    controller = RobotController(board, controller_timeout, kinematics_factory)
    auto = AutoCycle(controller)

    class CommandHandler(BaseHTTPRequestHandler):
        timeout = 5

        def handle_one_request(self):
            self.request_id = uuid.uuid4().hex[:12]
            self.request_body = None
            self.response_started = False
            try:
                super().handle_one_request()
            except Exception:
                LOGGER.exception("Unhandled HTTP failure request_id=%s request=%r response_started=%s",
                                 self.request_id, getattr(self, "requestline", ""), self.response_started)
                self.close_connection = True
                if not self.response_started and hasattr(self, "request_version"):
                    try:
                        self.respond(500, {"error": "Robot request failed"})
                    except OSError:
                        pass

        def log_message(self, format, *args):
            # Suppress the base handler's separate error messages.
            pass

        def log_request(self, code="-", size="-"):
            body = self.request_body
            if body is not None:
                body = body.decode("utf-8", errors="backslashreplace")
            LOGGER.debug("HTTP request_id=%s %r body=%r", self.request_id, self.requestline, body)

        def send_error(self, code, message=None, explain=None):
            super().send_error(code, message, explain)
            LOGGER.debug("HTTP response sent request_id=%s status=%s", self.request_id, code)

        def send_response(self, code, message=None):
            self.response_started = True
            super().send_response(code, message)
            self.send_header("X-Request-ID", self.request_id)
            # This HTTP/1.0 handler closes after one request. Tell pooled clients
            # before they try to reuse the command socket for immediate readback.
            self.send_header("Connection", "close")
            self.close_connection = True

        def respond(self, status, payload):
            try:
                body = json.dumps(payload, allow_nan=False).encode("utf-8")
            except (TypeError, ValueError, OverflowError):
                # Encode before sending headers so a bad SDK result cannot turn
                # into an EOF while the client waits for the HTTP status line.
                LOGGER.exception("Response JSON serialization failed request_id=%s status=%s",
                                 self.request_id, status)
                status = 500
                body = b'{"error":"Could not serialize robot response"}'
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            LOGGER.debug("HTTP response sent request_id=%s status=%s body=%s",
                         self.request_id, status, body.decode("utf-8"))

        def read_body(self):
            try:
                if self.headers.get("Transfer-Encoding") is not None:
                    raise ValueError("Transfer-Encoding is not supported")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("Request body must be between 1 and 4096 bytes")
                self.request_body = self.rfile.read(length)
                return json.loads(self.request_body)
            except (ValueError, UnicodeDecodeError) as exc:
                raise APIError(400, str(exc)) from exc
            except OSError as exc:
                raise APIError(408, "Could not read request body in time") from exc

        def respond_no_content(self):
            self.send_response(204)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", "0")
            self.end_headers()
            LOGGER.debug("HTTP response sent request_id=%s status=204 body=None", self.request_id)

        def run_operation(self, operation, may_move=False, no_content=False):
            try:
                payload = controller.execute(operation, may_move=may_move, request_id=self.request_id)
            except APIError as exc:
                LOGGER.warning("Robot API error request_id=%s status=%s message=%s",
                               self.request_id, exc.status, exc, exc_info=exc.status >= 500)
                self.respond(exc.status, {"error": str(exc)})
            except Exception:
                LOGGER.exception("Robot request failed request_id=%s", self.request_id)
                message = "Robot request failed"
                if may_move:
                    message += "; movement may have been sent. Read state before retrying"
                self.respond(500, {"error": message})
            else:
                if no_content:
                    self.respond_no_content()
                else:
                    self.respond(200, payload)

        def do_GET(self):
            if self.path == "/state":
                self.run_operation(controller.state)
            elif self.path == "/auto":
                self.respond(200, auto.status())
            else:
                self.respond(404, {"error": "Use GET /state or GET /auto"})

        def do_POST(self):
            path = self.path
            parts = path.split("/")
            is_step = (len(parts) == 4 and parts[1] == "joints"
                       and parts[2] in JOINTS and parts[3] == "step")
            is_angles = path == "/joints/angles"
            is_position = path == "/end-effector/position"
            is_auto = path in ("/auto", "/auto/stop")
            if not (is_step or is_angles or is_position or is_auto):
                self.respond(404, {"error": "Unknown endpoint or joint"})
                return

            if is_auto:
                try:
                    if path == "/auto":
                        self.respond(202, auto.start(self.request_id))
                    else:
                        payload = self.read_body()
                        run_id = payload.get("run_id") if isinstance(payload, dict) else None
                        if not isinstance(run_id, str) or not run_id:
                            raise APIError(400, "Expected a run_id")
                        self.respond(200, auto.stop(run_id))
                except APIError as exc:
                    self.respond(exc.status, {"error": str(exc)})
                return

            if auto.status()["status"] in AUTO_ACTIVE:
                self.respond(409, {"error": "Auto mode is running"})
                return
            try:
                payload = self.read_body()
                if is_step and payload not in ({"direction": "increase"}, {"direction": "decrease"}):
                    raise APIError(400, 'Expected {"direction":"increase"} or {"direction":"decrease"}')
                if is_angles:
                    if not isinstance(payload, dict) or not payload or not set(payload) <= set(JOINTS):
                        raise APIError(400, "Expected a nonempty map of J1, J3, J4, J5, J6 to angles")
                    for joint, angle in payload.items():
                        if type(angle) not in (int, float) or not -90 <= angle <= 90:
                            raise APIError(400, joint + " angle must be a finite number from -90 to 90")
                        if not math.isfinite(angle):
                            raise APIError(400, joint + " angle must be a finite number from -90 to 90")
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
                self.run_operation(lambda: controller.set_end_effector_position(payload),
                                   may_move=True, no_content=True)
            elif is_angles:
                self.run_operation(lambda: controller.set_angles(payload), may_move=True, no_content=True)
            else:
                self.run_operation(lambda: controller.step(parts[2], payload["direction"]),
                                   may_move=True, no_content=True)

    return CommandHandler


class HTTPSCommandServer(HTTPServer):
    def __init__(self, server_address, handler, tls_context):
        self.tls_context = tls_context
        super().__init__(server_address, handler)

    def get_request(self):
        connection, address = super().get_request()
        try:
            # The serial server must recover if a client never finishes TLS.
            timeout = connection.gettimeout()
            connection.settimeout(TLS_HANDSHAKE_TIMEOUT_SECONDS)
            connection = self.tls_context.wrap_socket(connection, server_side=True)
            connection.settimeout(timeout)
        except OSError:
            connection.close()
            raise
        return connection, address


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    parser.add_argument("--tls-cert", required=True, help="Path to the robot's PEM certificate")
    parser.add_argument("--tls-key", required=True, help="Path to the robot's PEM private key")
    args = parser.parse_args()

    tls_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls_context.minimum_version = ssl.TLSVersion.TLSv1_2
    try:
        tls_context.load_cert_chain(certfile=args.tls_cert, keyfile=args.tls_key)
    except OSError as error:
        parser.error(f"Could not load the TLS certificate or private key: {error}")
    handler = logging.StreamHandler()
    handler.addFilter(logging.Filter(LOGGER.name))
    logging.basicConfig(level=args.log_level,
                        format="%(asctime)s %(levelname)s [%(threadName)s] %(message)s",
                        handlers=[handler])

    sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/common_sdk")
    from common.ros_robot_controller_sdk import Board

    board = Board()
    if not callable(getattr(board, "pwm_servo_read_position", None)):
        parser.error("Installed Board SDK does not support pwm_servo_read_position")
    board.enable_reception()
    # HTTP requests and all SDK reads/movements execute serially.
    with HTTPSCommandServer((args.host, args.port), make_handler(board), tls_context) as server:
        print("Listening on https://{}:{} (Ctrl+C to stop)".format(
            *server.server_address), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
