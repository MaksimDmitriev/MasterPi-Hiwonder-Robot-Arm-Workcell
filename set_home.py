import time

from command_server import MOVE_DURATION_SECONDS
from serial_ownership import open_board

if __name__ == "__main__":
    board = open_board()
    # Moves the arm to these servo positions.
    board.pwm_servo_set_position(
        MOVE_DURATION_SECONDS,
        [[1, 2500], [3, 1336], [4, 2460], [5, 1529], [6, 1480]],
    )
    time.sleep(MOVE_DURATION_SECONDS)
