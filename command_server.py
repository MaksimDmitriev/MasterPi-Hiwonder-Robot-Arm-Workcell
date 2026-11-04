"""Read controller PWM state and execute HTTP robot commands serially."""

import argparse
import json
import logging
import math
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer

from robot_kinematics import ArmCoordinate, UnreachableCoordinateError
from rpc_client import MasterPiRPCClient, RPCTransportError


MOVE_DURATION_SECONDS = 3.0
MOVE_DURATION_MS = int(MOVE_DURATION_SECONDS * 1000)
STEP_PULSE = 50
MIN_PULSE = 500
MAX_PULSE = 2500
CONTROLLER_TIMEOUT_SECONDS = 5.0
JOINTS = {"J1": 1, "J3": 3, "J4": 4, "J5": 5, "J6": 6}
LOGGER = logging.getLogger(__name__)


class APIError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def validate_step(payload):
    if payload not in ({"direction": "increase"}, {"direction": "decrease"}):
        raise APIError(400, 'Expected {"direction":"increase"} or {"direction":"decrease"}')


def validate_angles(payload):
    if not isinstance(payload, dict) or not payload or not set(payload) <= set(JOINTS):
        raise APIError(400, "Expected a nonempty map of J1, J3, J4, J5, J6 to angles")
    for joint, angle in payload.items():
        if type(angle) not in (int, float) or not -90 <= angle <= 90 or not math.isfinite(angle):
            raise APIError(400, joint + " angle must be a finite number from -90 to 90")


def validate_coordinate(payload):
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

    def execute(self, operation, may_move=False, request_id="local", deadline=None):
        # Both RPC processes run on the same Pi and share its monotonic clock.
        # Reject expired requests even if they waited in the RPC server's queue.
        operation_deadline = time.monotonic() + self.timeout
        if deadline is not None:
            operation_deadline = min(operation_deadline, deadline)
        if operation_deadline <= time.monotonic():
            raise APIError(503, "Controller request expired before dispatch")
        # A stalled SDK call retains this lock. Never queue a movement that could
        # execute later after its HTTP request has already failed.
        if not self.lock.acquire(blocking=False):
            LOGGER.warning("Controller busy request_id=%s may_move=%s", request_id, may_move)
            raise APIError(503, "Controller is busy with a previous request")
        self.deadline = operation_deadline
        done = threading.Event()
        result = {}

        def work():
            started = time.monotonic()
            LOGGER.info("Controller operation started may_move=%s", may_move)
            try:
                result["value"] = operation()
            except Exception as exc:
                result["error"] = exc
            finally:
                LOGGER.info("Controller worker finished elapsed_ms=%.1f failed=%s",
                            (time.monotonic() - started) * 1000, "error" in result)
                self.lock.release()
                done.set()

        threading.Thread(target=work, daemon=True, name="robot-" + request_id).start()
        if not done.wait(max(0, self.deadline - time.monotonic())):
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
        LOGGER.info("PWM read started joint=%s servo_id=%s", joint, JOINTS[joint])
        try:
            value = self.board.pwm_servo_read_position(JOINTS[joint])
        except Exception as exc:
            raise APIError(503, "Could not read controller position for " + joint) from exc
        LOGGER.debug("PWM raw result joint=%s value=%r type=%s elapsed_ms=%.1f",
                     joint, value, type(value).__name__, (time.monotonic() - started) * 1000)
        # SDK versions may return a scalar or a one-element list/tuple.
        if isinstance(value, (list, tuple)) and len(value) == 1:
            value = value[0]
        if type(value) is not int or not MIN_PULSE <= value <= MAX_PULSE:
            raise APIError(503, "No valid controller position for " + joint)
        LOGGER.info("PWM read completed joint=%s pulse=%s elapsed_ms=%.1f",
                    joint, value, (time.monotonic() - started) * 1000)
        return value

    def state(self):
        LOGGER.info("State read started")
        kinematics = self.get_kinematics()
        pulses = {joint: self.read_pulse(joint) for joint in JOINTS}
        self.check_deadline()
        LOGGER.info("Forward kinematics started")
        try:
            position = kinematics.read_position(
                {JOINTS[joint]: pulse for joint, pulse in pulses.items() if joint != "J1"}
            )
        except Exception as exc:
            raise APIError(503, "Could not calculate end effector position from controller PWM") from exc
        self.check_deadline()
        LOGGER.debug("Forward kinematics result=%r", position)
        LOGGER.info("State read completed")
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
            LOGGER.info("Kinematics SDK loading started")
            try:
                self.kinematics = self.kinematics_factory(self.board)
            except Exception as exc:
                raise APIError(503, "Could not load MasterPi inverse kinematics") from exc
            LOGGER.info("Kinematics SDK loading completed")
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


class RemoteController:
    """Send complete operations to the existing MasterPi process over loopback."""

    def __init__(self, client=None, timeout=CONTROLLER_TIMEOUT_SECONDS):
        self.client = client or MasterPiRPCClient()
        self.timeout = timeout
        self.deadline = 0
        self.request_id = "local"

    def execute(self, operation, may_move=False, request_id="local"):
        self.deadline = time.monotonic() + self.timeout
        self.request_id = request_id
        try:
            return operation()
        except RPCTransportError as exc:
            message = "MasterPi RPC unavailable or invalid: " + str(exc)
            if may_move:
                message += "; movement may have been sent. Read state before retrying"
            raise APIError(503, message) from exc

    def request(self, operation, payload=None, expected_status=204):
        remaining = self.deadline - time.monotonic()
        if remaining <= 0:
            raise APIError(503, "Controller request expired before RPC dispatch")
        result = self.client.call("WorkcellRequest", {
            "operation": operation, "payload": payload,
            "deadline": self.deadline, "request_id": self.request_id,
        }, timeout=remaining + 0.5)
        if (not isinstance(result, dict) or set(result) != {"status", "payload"}
                or type(result["status"]) is not int):
            raise RPCTransportError("Invalid WorkcellRequest result")
        status, body = result["status"], result["payload"]
        if status in (400, 409, 422, 500, 503) and isinstance(body, dict) and isinstance(body.get("error"), str):
            raise APIError(status, body["error"])
        if status != expected_status:
            raise RPCTransportError("Unexpected WorkcellRequest status: " + str(status))
        if expected_status == 204 and body is not None:
            raise RPCTransportError("Movement RPC returned an unexpected body")
        if expected_status == 200 and (not isinstance(body, dict)
                                      or set(body) != {"joints", "end_effector_position"}):
            raise RPCTransportError("State RPC returned an invalid state")
        return body

    def state(self):
        return self.request("state", expected_status=200)

    def step(self, joint, direction):
        return self.request("step", {"joint": joint, "direction": direction})

    def set_angles(self, angles):
        return self.request("angles", angles)

    def set_end_effector_position(self, coordinate):
        return self.request("position", coordinate)



def make_handler(board=None, controller_timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None,
                 controller=None):
    if controller is None:
        controller = RobotController(board, controller_timeout, kinematics_factory)

    class CommandHandler(BaseHTTPRequestHandler):
        timeout = 5

        def handle_one_request(self):
            self.request_id = uuid.uuid4().hex[:12]
            self.response_started = False
            started = time.monotonic()
            LOGGER.info("HTTP connection accepted request_id=%s client=%s",
                        self.request_id, self.client_address)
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
                        LOGGER.exception("Could not send error response request_id=%s", self.request_id)
            finally:
                LOGGER.info("HTTP request finished request_id=%s elapsed_ms=%.1f",
                            self.request_id, (time.monotonic() - started) * 1000)

        def log_message(self, format, *args):
            LOGGER.info("HTTP request_id=%s %s", self.request_id, format % args)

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
            LOGGER.info("HTTP response sent request_id=%s status=%s bytes=%s",
                        self.request_id, status, len(body))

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

        def respond_no_content(self):
            self.send_response(204)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", "0")
            self.end_headers()
            LOGGER.info("HTTP response sent request_id=%s status=204 bytes=0", self.request_id)

        def run_operation(self, operation, may_move=False, no_content=False):
            LOGGER.info("HTTP dispatch request_id=%s method=%s path=%s may_move=%s",
                        self.request_id, self.command, self.path, may_move)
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
            else:
                self.respond(404, {"error": "Use GET /state"})

        def do_POST(self):
            parts = self.path.split("/")
            is_step = (len(parts) == 4 and parts[1] == "joints"
                       and parts[2] in JOINTS and parts[3] == "step")
            is_angles = self.path == "/joints/angles"
            is_position = self.path == "/end-effector/position"
            if not (is_step or is_angles or is_position):
                self.respond(404, {"error": "Unknown endpoint or joint"})
                return
            try:
                payload = self.read_body()
                if is_step:
                    validate_step(payload)
                if is_angles:
                    validate_angles(payload)
                if is_position:
                    validate_coordinate(payload)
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--rpc-port", type=int, default=9030,
                        help="MasterPi RPC port on this Pi (127.0.0.1)")
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    args = parser.parse_args()
    logging.basicConfig(level=args.log_level,
                        format="%(asctime)s %(levelname)s [%(threadName)s] %(message)s")

    controller = RemoteController(MasterPiRPCClient(port=args.rpc_port))
    LOGGER.info("MasterPi RPC backend configured address=127.0.0.1:%s; controller_timeout_seconds=%s",
                args.rpc_port, CONTROLLER_TIMEOUT_SECONDS)
    with HTTPServer((args.host, args.port), make_handler(controller=controller)) as server:
        print("Listening on http://{}:{} (Ctrl+C to stop)".format(
            *server.server_address), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
