import sys
import time

sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/common_sdk")

class Arm:
    def __init__(self):
        from common.ros_robot_controller_sdk import Board

        self.board = Board()

    def set_servo_pulses(self, positions, duration_seconds=1.5):
        if not positions:
            return

        commands = []
        for servo_id, pulse in positions:
            if not 1 <= servo_id <= 6:
                raise ValueError("Servo ID must be between 1 and 6")

            pulse = max(500, min(2500, int(pulse)))
            commands.append([servo_id, pulse])

        self.board.pwm_servo_set_position(duration_seconds, commands)
        time.sleep(duration_seconds)


if __name__ == "__main__":
    arm = Arm()

    # Moves the arm to these servo positions.
    arm.set_servo_pulses(
        [(1, 2500), (3, 1336), (4, 2460), (5, 1529), (6, 1480)],
        duration_seconds=1.5,
    )
