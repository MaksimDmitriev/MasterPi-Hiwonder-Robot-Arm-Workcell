import sys
import time

sys.path.insert(0, "/home/pi/MasterPi/masterpi_sdk/common_sdk")

if __name__ == "__main__":
    from common.ros_robot_controller_sdk import Board

    board = Board()
    duration_seconds = 1.5

    # Moves the arm to these servo positions.
    board.pwm_servo_set_position(
        duration_seconds,
        [[1, 2500], [3, 1336], [4, 2460], [5, 1529], [6, 1480]],
    )
    time.sleep(duration_seconds)
