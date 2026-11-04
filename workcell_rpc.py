"""Register PWM readback and workcell operations on MasterPi's existing Board."""

import json
import logging
import math

from command_server import (
    APIError, CONTROLLER_TIMEOUT_SECONDS, JOINTS, RobotController,
    validate_angles, validate_coordinate, validate_step,
)


LOGGER = logging.getLogger(__name__)


class WorkcellRPC:
    def __init__(self, board, timeout=CONTROLLER_TIMEOUT_SECONDS, kinematics_factory=None):
        if not callable(getattr(board, "pwm_servo_read_position", None)):
            raise ValueError("Installed Board SDK does not support pwm_servo_read_position")
        if getattr(board, "enable_recv", False) is not True:
            raise ValueError("MasterPi must enable Board reception before registering workcell RPC")
        self.controller = RobotController(board, timeout, kinematics_factory)

    def run(self, operation, deadline, request_id, may_move=False, no_content=False):
        try:
            if deadline is not None:
                try:
                    valid = type(deadline) in (int, float) and math.isfinite(deadline)
                except OverflowError:
                    valid = False
                if not valid:
                    raise APIError(400, "deadline must be a finite monotonic timestamp on this Pi")
            if not isinstance(request_id, str) or not 1 <= len(request_id) <= 64:
                raise APIError(400, "request_id must contain 1 to 64 characters")
            value = self.controller.execute(operation, may_move=may_move,
                                            request_id=request_id, deadline=deadline)
            if no_content:
                return {"status": 204, "payload": None}
            try:
                json.dumps(value, allow_nan=False)
            except (TypeError, ValueError, OverflowError) as exc:
                raise APIError(500, "Could not serialize robot response") from exc
            return {"status": 200, "payload": value}
        except APIError as exc:
            LOGGER.warning("Workcell RPC failed request_id=%s status=%s message=%s",
                           request_id, exc.status, exc, exc_info=exc.status >= 500)
            return {"status": exc.status, "payload": {"error": str(exc)}}
        except Exception:
            LOGGER.exception("Workcell RPC failed request_id=%s", request_id)
            message = "Robot request failed"
            if may_move:
                message += "; movement may have been sent. Read state before retrying"
            return {"status": 500, "payload": {"error": message}}

    def get_pwm_servo_position(self, servo_id, deadline=None, request_id="rpc"):
        def read():
            joint = next((joint for joint, channel in JOINTS.items()
                          if type(servo_id) is int and channel == servo_id), None)
            if joint is None:
                raise APIError(400, "servo_id must be one of 1, 3, 4, 5, 6")
            return {"servo_id": servo_id, "pulse": self.controller.read_pulse(joint)}

        return self.run(read, deadline, request_id)

    def request(self, operation, payload=None, deadline=None, request_id="rpc"):
        may_move = operation in ("step", "angles", "position")

        def execute():
            if operation == "state":
                if payload is not None and payload != {}:
                    raise APIError(400, "state does not accept a payload")
                return self.controller.state()
            if operation == "step":
                if (not isinstance(payload, dict) or set(payload) != {"joint", "direction"}
                        or not isinstance(payload["joint"], str) or payload["joint"] not in JOINTS):
                    raise APIError(400, "Expected joint and direction for step")
                validate_step({"direction": payload["direction"]})
                return self.controller.step(payload["joint"], payload["direction"])
            if operation == "angles":
                validate_angles(payload)
                return self.controller.set_angles(payload)
            if operation == "position":
                validate_coordinate(payload)
                return self.controller.set_end_effector_position(payload)
            raise APIError(400, "Unknown workcell operation")

        LOGGER.info("Workcell RPC dispatch request_id=%s operation=%s", request_id, operation)
        return self.run(execute, deadline, request_id, may_move=may_move, no_content=may_move)


def register_rpc_methods(dispatcher, board, log_level="INFO"):
    """Called by rpc_server.set_board(), which the supplied MasterPi calls twice."""
    names = ("GetPWMServoPosition", "WorkcellRequest")
    existing = []
    for name in names:
        try:
            existing.append(dispatcher[name])
        except KeyError:
            existing.append(None)
    if any(method is not None for method in existing):
        service = getattr(existing[0], "__self__", None)
        if (isinstance(service, WorkcellRPC) and service.controller.board is board
                and existing[0] == service.get_pwm_servo_position
                and existing[1] == service.request):
            return service
        raise ValueError("Workcell RPC method names are already registered by another service")
    service = WorkcellRPC(board)
    LOGGER.setLevel(log_level)
    logging.getLogger("command_server").setLevel(log_level)
    dispatcher[names[0]] = service.get_pwm_servo_position
    dispatcher[names[1]] = service.request
    LOGGER.info("Workcell RPC registered; reusing MasterPi Board; controller_timeout_seconds=%s",
                service.controller.timeout)
    return service
