"""Cartesian readback derived from the installed MasterPi SDK and controller PWM.

Geometry/calibration conventions:
https://github.com/Hiwonder/MasterPi/tree/main/masterpi_sdk/kinematics_sdk/kinematics
"""

import math
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class ArmCoordinate:
    x: float
    y: float
    z: float


class UnreachableCoordinateError(ValueError):
    pass


def position_from_pulses(pulses, servo_ranges, links, deviations):
    """Return estimated XYZ in cm using the inverse of the SDK's servo mapping."""
    angles = {}
    for servo_id in (3, 4, 5, 6):
        pulse_min, pulse_max, angle_min, angle_max = servo_ranges[servo_id]
        scale = (pulse_max - pulse_min) / (angle_max - angle_min)
        pulse = pulses[servo_id] - deviations[str(servo_id)]
        midpoint = (pulse_min + pulse_max) / 2
        if servo_id in (3, 4):
            angle = (pulse - midpoint) / scale
        elif servo_id == 5:
            angle = 90 - (pulse - midpoint) / scale
        else:
            angle = (pulse - pulse_min) / scale - (angle_max - angle_min) / 2 + 90
        angles[servo_id] = math.radians(angle)

    shoulder = angles[5]
    forearm = shoulder - angles[4]
    tool = forearm + angles[3]
    radial = sum(links[key] * math.cos(angle) for key, angle in
                 (("L2", shoulder), ("L3", forearm), ("L4", tool)))
    height = links["L1"] + sum(links[key] * math.sin(angle) for key, angle in
                              (("L2", shoulder), ("L3", forearm), ("L4", tool)))
    position = {
        "x": radial * math.cos(angles[6]),
        "y": radial * math.sin(angles[6]),
        "z": height,
    }
    if not all(math.isfinite(value) for value in position.values()):
        raise ValueError("Invalid kinematics calibration or position")
    return {axis: round(value, 4) for axis, value in position.items()}


class MasterPiKinematics:
    def __init__(self, board):
        from kinematics import arm_move_ik

        self.sdk = arm_move_ik
        self.arm = arm_move_ik.ArmIK()
        self.arm.board = board

    def move_to(
        self,
        coordinate: ArmCoordinate,
        pitch: float = -90,
        pitch_min: float = -90,
        pitch_max: float = 0,
        move_time_ms: int = 800,
    ) -> None:
        """Match the dashboard KinematicsArm.move_to using this controller's board."""
        result = self.arm.setPitchRangeMoving(
            (coordinate.x, coordinate.y, coordinate.z),
            pitch, pitch_min, pitch_max, move_time_ms,
        )
        if result is False:
            raise UnreachableCoordinateError(f"Arm coordinate is unreachable: {coordinate}")
        time.sleep(result[2] / 1000)

    def read_position(self, pulses):
        ranges = {servo_id: getattr(self.arm, "servo{}Range".format(servo_id))
                  for servo_id in (3, 4, 5, 6)}
        return position_from_pulses(
            pulses, ranges, self.sdk.ik.getLinkLength(), self.sdk.deviation_data,
        )
