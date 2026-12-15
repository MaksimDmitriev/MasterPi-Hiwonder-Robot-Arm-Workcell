"""Read controller PWM state and execute HTTPS robot commands serially."""

import argparse
import hashlib
import hmac
import json
import logging
import math
import re
import ssl
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import NamedTuple, Optional

from robot_kinematics import ArmCoordinate, UnreachableCoordinateError


MOVE_DURATION_SECONDS = 3.0
MOVE_DURATION_MS = int(MOVE_DURATION_SECONDS * 1000)
STEP_PULSE = 50
MIN_PULSE = 500
MAX_PULSE = 2500
CONTROLLER_TIMEOUT_SECONDS = 5.0
TLS_HANDSHAKE_TIMEOUT_SECONDS = 5.0
JOG_LEASE_SECONDS = 1.0
JOG_RETRY_SECONDS = 0.2
JOG_PULSE_PER_SECOND = 250
JOG_HOLD_SECONDS = 0.1
JOINTS = {"J1": 1, "J3": 3, "J4": 4, "J5": 5, "J6": 6}
LOGGER = logging.getLogger(__name__)
TOKEN_PATTERN = re.compile(r"[0-9a-f]{64}")
TAKEOVER_BUSY = "Robot is busy. Try connecting again when it stops."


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


class JointJog:
    def __init__(self, joint, jog_id):
        self.joint = joint
        self.jog_id = jog_id
        self.expires = time.monotonic() + JOG_LEASE_SECONDS


class RobotController:
    def __init__(self, board, timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None):
        self.board = board
        self.timeout = timeout
        self.lock = threading.Lock()
        self.deadline = 0
        self.jog = None
        self.jog_settles_at = 0
        self.kinematics_factory = kinematics_factory or create_kinematics
        self.kinematics = None

    def execute(self, operation, may_move=False, request_id="local", allow_jog=False):
        # A stalled SDK call retains this lock. Never queue a movement that could
        # execute later after its HTTP request has already failed.
        if not self.lock.acquire(blocking=False):
            LOGGER.warning("Controller busy request_id=%s may_move=%s", request_id, may_move)
            raise APIError(503, "Controller is busy with a previous request")
        if self.jog is not None and not allow_jog:
            self.lock.release()
            raise APIError(409, "Joint jog is active")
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

    def start_jog(self, joint, jog_id, direction):
        if self.jog is not None:
            raise APIError(409, "Joint jog is active")
        current = self.read_pulse(joint)
        target = MAX_PULSE if direction == "increase" else MIN_PULSE
        if current == target:
            raise APIError(409, "Joint angle limit reached")
        self.check_deadline()
        jog = JointJog(joint, jog_id)
        self.jog = jog
        # Arm the watchdog before writing because a failed write can have moved the joint.
        self.schedule_jog_check(jog, JOG_LEASE_SECONDS)
        duration = abs(target - current) / JOG_PULSE_PER_SECOND
        self.board.pwm_servo_set_position(duration, [[JOINTS[joint], target]])

    def refresh_jog(self, joint, jog_id):
        jog = self.jog
        if (jog is None or (jog.joint, jog.jog_id) != (joint, jog_id)
                or time.monotonic() >= jog.expires):
            raise APIError(409, "Joint jog is no longer active")
        jog.expires = time.monotonic() + JOG_LEASE_SECONDS

    def stop_jog(self, joint, jog_id):
        jog = self.jog
        if jog is None:
            return
        if (jog.joint, jog.jog_id) != (joint, jog_id):
            raise APIError(409, "Joint jog is no longer active")
        current = self.read_pulse(joint)
        self.check_deadline()
        self.board.pwm_servo_set_position(JOG_HOLD_SECONDS, [[JOINTS[joint], current]])
        self.jog_settles_at = time.monotonic() + JOG_HOLD_SECONDS
        self.jog = None

    def schedule_jog_check(self, jog, delay):
        timer = threading.Timer(delay, self.check_jog_lease, args=(jog,))
        timer.daemon = True
        timer.start()

    def check_jog_lease(self, jog):
        def expire():
            if self.jog is not jog:
                return
            remaining = jog.expires - time.monotonic()
            if remaining > 0:
                self.schedule_jog_check(jog, remaining)
            else:
                self.stop_jog(jog.joint, jog.jog_id)

        if self.jog is not jog:
            return
        try:
            self.execute(expire, may_move=True, request_id="jog-watchdog", allow_jog=True)
        except Exception:
            LOGGER.exception("Joint jog watchdog could not hold joint=%s", jog.joint)
            self.schedule_jog_check(jog, JOG_RETRY_SECONDS)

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
            if self.controller.jog is not None:
                raise APIError(409, "Joint jog is active")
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


def load_token_hashes(path):
    with open(path, encoding="utf-8") as config:
        pairings = json.load(config)
    if (not isinstance(pairings, dict) or not pairings or
            any(not isinstance(digest, str) or not TOKEN_PATTERN.fullmatch(digest)
                for digest in pairings.values()) or len(set(pairings.values())) != len(pairings)):
        raise ValueError("Expected a nonempty JSON map of phone labels to distinct lowercase SHA-256 digests")
    return tuple(pairings.values())


def make_handler(board, controller_timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None,
                 token_hashes=None):
    controller = RobotController(board, controller_timeout, kinematics_factory)
    auto = AutoCycle(controller)
    command_lock = threading.Lock()
    active_controller = None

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
            if code == 401:
                self.send_header("WWW-Authenticate", "Bearer")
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

        def run_operation(self, operation, may_move=False, no_content=False, allow_jog=False):
            try:
                payload = controller.execute(operation, may_move=may_move, request_id=self.request_id,
                                             allow_jog=allow_jog)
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

        def authenticate(self):
            credentials = self.headers.get_all("Authorization", [])
            if len(credentials) == 1:
                scheme, _, token = credentials[0].partition(" ")
                if scheme.lower() == "bearer" and TOKEN_PATTERN.fullmatch(token):
                    digest = hashlib.sha256(token.encode("ascii")).hexdigest()
                    for registered in token_hashes:
                        if hmac.compare_digest(digest, registered):
                            return registered
            self.respond(401, {"error": "Phone is not paired with this robot"})

        def claim_control(self, pairing):
            nonlocal active_controller
            if active_controller == pairing:
                return
            if not controller.lock.acquire(blocking=False):
                raise APIError(409, TAKEOVER_BUSY)
            try:
                if (controller.jog is not None or time.monotonic() < controller.jog_settles_at
                        or auto.status()["status"] in AUTO_ACTIVE):
                    raise APIError(409, TAKEOVER_BUSY)
                active_controller = pairing
            finally:
                controller.lock.release()

        def do_GET(self):
            pairing = self.authenticate() if token_hashes is not None else None
            if token_hashes is not None and pairing is None:
                return
            if self.path == "/state":
                def read_state():
                    state = controller.state()
                    if token_hashes is not None:
                        state["has_control"] = pairing == active_controller
                    return state

                self.run_operation(read_state)
            elif self.path == "/control" and token_hashes is not None:
                self.respond(200, {"has_control": pairing == active_controller})
            elif self.path == "/auto":
                self.respond(200, auto.status())
            else:
                self.respond(404, {"error": "Unknown endpoint"})

        def run_jog(self, joint, payload):
            if not isinstance(payload, dict):
                raise APIError(400, "Expected a joint jog object")
            action, jog_id = payload.get("action"), payload.get("jog_id")
            if not isinstance(jog_id, str) or not 1 <= len(jog_id) <= 64:
                raise APIError(400, "Expected a jog_id")
            if action == "start" and set(payload) == {"action", "jog_id", "direction"}:
                direction = payload["direction"]
                if direction not in ("increase", "decrease"):
                    raise APIError(400, "Expected increase or decrease")

                def start():
                    # Auto cannot start while this controller operation owns the lock.
                    if auto.status()["status"] in AUTO_ACTIVE:
                        raise APIError(409, "Auto mode is running")
                    controller.start_jog(joint, jog_id, direction)

                self.run_operation(start, may_move=True, no_content=True, allow_jog=True)
            elif action in ("keepalive", "stop") and set(payload) == {"action", "jog_id"}:
                stopping = action == "stop"
                update = controller.stop_jog if stopping else controller.refresh_jog
                self.run_operation(lambda: update(joint, jog_id), may_move=stopping,
                                   no_content=True, allow_jog=True)
            else:
                raise APIError(400, "Expected start, keepalive, or stop jog payload")

        def do_POST(self):
            if token_hashes is None:
                self.run_command()
                return
            pairing = self.authenticate()
            if pairing is None:
                return
            claiming = self.path == "/control/claim"
            # The command gate covers authorization through dispatch, including Auto start.
            if not command_lock.acquire(blocking=False):
                self.respond(409, {"error": TAKEOVER_BUSY if claiming else "Robot is busy"})
                return
            try:
                if claiming:
                    self.claim_control(pairing)
                    self.respond_no_content()
                elif pairing == active_controller:
                    self.run_command()
                else:
                    self.respond(403, {"error": "This phone does not have control. Connect to take control."})
            except APIError as exc:
                self.respond(exc.status, {"error": str(exc)})
            finally:
                command_lock.release()

        def run_command(self):
            path = self.path
            parts = path.split("/")
            is_step = (len(parts) == 4 and parts[1] == "joints"
                       and parts[2] in JOINTS and parts[3] == "step")
            is_jog = (len(parts) == 4 and parts[1] == "joints"
                      and parts[2] in JOINTS and parts[3] == "jog")
            is_angles = path == "/joints/angles"
            is_position = path == "/end-effector/position"
            is_auto = path in ("/auto", "/auto/stop")
            if not (is_step or is_jog or is_angles or is_position or is_auto):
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
                if is_jog:
                    self.run_jog(parts[2], payload)
                    return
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


class HTTPSCommandServer(ThreadingHTTPServer):
    def __init__(self, server_address, handler, tls_context):
        self.tls_context = tls_context
        super().__init__(server_address, handler)

    def get_request(self):
        connection, address = super().get_request()
        try:
            # Limit how long a client can stall the TLS accept loop.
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
    parser.add_argument("--token-hashes", required=True, help="Path to the JSON file of paired phone token hashes")
    args = parser.parse_args()
    try:
        token_hashes = load_token_hashes(args.token_hashes)
    except (OSError, ValueError) as error:
        parser.error(f"Could not load paired phone token hashes: {error}")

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
    # HTTP can report conflicts while the controller serializes SDK operations.
    handler = make_handler(board, token_hashes=token_hashes)
    with HTTPSCommandServer((args.host, args.port), handler, tls_context) as server:
        print("Listening on https://{}:{} (Ctrl+C to stop)".format(
            *server.server_address), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
