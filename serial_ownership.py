"""Check existing Linux UART users before creating a standalone SDK Board."""

import os
from pathlib import Path
import stat
import sys


CONTROLLER_DEVICE = "/dev/ttyAMA0"
SDK_DIRECTORY = "/home/pi/MasterPi/masterpi_sdk/common_sdk"


class SerialPortInUseError(RuntimeError):
    pass


def serial_port_users(device=CONTROLLER_DEVICE, proc_directory="/proc"):
    """Inspect accessible /proc descriptors, including aliases of the device.

    This is a startup diagnostic, not a kernel lock against future port opens.
    Like unprivileged fuser, it cannot inspect another user's protected FDs.
    """
    target = Path(device).stat()
    processes = Path(proc_directory)
    if not processes.is_dir():
        raise RuntimeError("Serial ownership checks require Linux /proc")
    users = []
    for process in processes.iterdir():
        if not process.name.isdecimal():
            continue
        try:
            descriptors = list((process / "fd").iterdir())
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        for descriptor in descriptors:
            try:
                opened = descriptor.stat()
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
            same_device = (stat.S_ISCHR(target.st_mode)
                           and stat.S_ISCHR(opened.st_mode)
                           and target.st_rdev == opened.st_rdev)
            if same_device or os.path.samestat(target, opened):
                try:
                    command = (process / "comm").read_text().strip()
                except (FileNotFoundError, ProcessLookupError, PermissionError):
                    command = "unknown"
                users.append((int(process.name), command))
                break
    return sorted(users)


def open_board(device=CONTROLLER_DEVICE):
    """Only standalone entry points open a UART; embedded HTTP reuses a Board."""
    users = serial_port_users(device)
    if users:
        owners = ", ".join("{} (PID {})".format(command, pid) for pid, command in users)
        raise SerialPortInUseError(
            "{} is already open by {}. No second Board was created. "
            "To keep MasterPi running, install the shared-Board HTTP hook "
            "with install_masterpi_http.py; see README.md.".format(device, owners)
        )
    sys.path.insert(0, SDK_DIRECTORY)
    from common.ros_robot_controller_sdk import Board

    return Board(device=device)
