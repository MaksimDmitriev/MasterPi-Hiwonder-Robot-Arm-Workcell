import sys
import time

from command_server import MOVE_DURATION_SECONDS

sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/common_sdk")

if __name__ == "__main__":
    from common.ros_robot_controller_sdk import Board

    board = Board()
    # Moves the arm to these servo positions.
    board.pwm_servo_set_position(
        MOVE_DURATION_SECONDS,
        [[1, 2500], [3, 1336], [4, 2460], [5, 1529], [6, 1480]],
    )
    time.sleep(MOVE_DURATION_SECONDS)
