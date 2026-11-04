import contextlib
import http.client
import io
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

import command_server
import install_masterpi_http
import serial_ownership


MASTERPI_SOURCE = '''import sys

board = Board()
board.enable_reception()

def startTruckPi():
    cam = Camera()
    cam.camera_open()
    Running.cam = cam

    while True:
        break
'''


class SharedBoardHttpTests(unittest.TestCase):
    def setUp(self):
        self.board = Mock(enable_recv=True)
        self.positions = {1: 1500, 3: 1500, 4: 1500, 5: 1500, 6: 1500}
        self.board.pwm_servo_read_position.side_effect = self.positions.__getitem__
        self.ik = Mock()
        self.ik.read_position.return_value = {"x": 0, "y": 6, "z": 18}
        self.factory = Mock(return_value=self.ik)

    def start(self):
        server = command_server.start_http_server(
            self.board, host="127.0.0.1", port=0, kinematics_factory=self.factory,
        )
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return server

    def request(self, server, method, path, body=None):
        connection = http.client.HTTPConnection(*server.server_address, timeout=3)
        try:
            connection.request(method, path, json.dumps(body) if body is not None else None)
            response = connection.getresponse()
            return response.status, response.read()
        finally:
            connection.close()

    def test_existing_board_serves_fresh_state_and_moves_without_opening_uart(self):
        with patch("command_server.open_board", side_effect=AssertionError("Second UART open")):
            server = self.start()
            self.board.enable_reception.assert_not_called()
            self.board.pwm_servo_set_position.assert_not_called()
            self.factory.assert_not_called()

            status, body = self.request(server, "GET", "/state")
            self.assertEqual(status, 200)
            self.assertEqual(json.loads(body)["joints"]["J6"], 0)
            self.positions[6] = 1600
            _, body = self.request(server, "GET", "/state")
            self.assertEqual(json.loads(body)["joints"]["J6"], 9)

            with patch("command_server.time.sleep") as sleep:
                self.assertEqual(self.request(server, "POST", "/joints/angles", {"J6": 18}),
                                 (204, b""))
            self.board.pwm_servo_set_position.assert_called_once_with(3.0, [[6, 1700]])
            sleep.assert_called_once_with(3.0)
            self.factory.assert_called_once_with(self.board)

    def test_receiver_must_be_enabled_by_the_owner(self):
        self.board.enable_recv = False
        with self.assertRaisesRegex(ValueError, "Enable Board reception"):
            self.start()
        self.board.enable_reception.assert_not_called()

    def test_incompatible_sdk_rejected_before_listener_starts(self):
        with self.assertRaisesRegex(ValueError, "pwm_servo_read_position"):
            command_server.start_http_server(object(), host="127.0.0.1", port=0)

    def test_listener_collision_is_reported_synchronously(self):
        server = self.start()
        with self.assertRaises(OSError):
            command_server.start_http_server(self.board, *server.server_address)
        self.board.pwm_servo_set_position.assert_not_called()


class InstallerTests(unittest.TestCase):
    def test_hook_reuses_vendor_board_after_vendor_camera_setup(self):
        existing_board = Mock(enable_recv=True)
        factory = Mock(return_value=existing_board)
        camera = Mock()
        running = types.SimpleNamespace(cam=None)
        project = Path(__file__).resolve().parents[1]
        patched = install_masterpi_http.add_http_hook(MASTERPI_SOURCE, project)
        environment = {"Board": factory, "Camera": Mock(return_value=camera), "Running": running}
        with patch("command_server.start_http_server") as start:
            def check_setup(board, **kwargs):
                self.assertIs(board, existing_board)
                self.assertIs(running.cam, camera)
                camera.camera_open.assert_called_once()
            start.side_effect = check_setup
            exec(compile(patched, "MasterPi.py", "exec"), environment)
            environment["startTruckPi"]()
        factory.assert_called_once_with()
        existing_board.enable_reception.assert_called_once_with()
        start.assert_called_once_with(existing_board, host="0.0.0.0", port=8000, log_level="INFO")

    def test_repeated_install_does_not_duplicate_hook(self):
        patched = install_masterpi_http.add_http_hook(MASTERPI_SOURCE, "/home/pi/workcell")
        self.assertEqual(install_masterpi_http.add_http_hook(patched, "/home/pi/workcell"), patched)

    def test_reconfiguration_requires_review(self):
        patched = install_masterpi_http.add_http_hook(MASTERPI_SOURCE, "/home/pi/workcell")
        with self.assertRaisesRegex(ValueError, "different workcell hook"):
            install_masterpi_http.add_http_hook(patched, "/home/pi/workcell", port=8001)

    def test_unknown_vendor_layout_rejected(self):
        for source in ("", MASTERPI_SOURCE.replace("startTruckPi", "other_start"),
                       MASTERPI_SOURCE.replace("Running.cam = cam", "Other.cam = cam"),
                       MASTERPI_SOURCE.replace("    while True:", "    other_setup()\n    while True:")):
            with self.subTest(source=source[:40]), self.assertRaisesRegex(ValueError, "Unsupported"):
                install_masterpi_http.add_http_hook(source, "/home/pi/workcell")

    def test_preview_preserves_source_and_apply_preserves_backup_and_mode(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            target = root / "MasterPi.py"
            target.write_text(MASTERPI_SOURCE)
            target.chmod(0o755)
            project = Path(__file__).resolve().parents[1]
            arguments = ["install_masterpi_http.py", "--masterpi", str(target),
                         "--project-directory", str(project)]
            with contextlib.redirect_stdout(io.StringIO()):
                with patch.object(sys, "argv", arguments):
                    install_masterpi_http.main()
                self.assertEqual(target.read_text(), MASTERPI_SOURCE)
                self.assertFalse(target.with_name("MasterPi.py.workcell-http.bak").exists())
                with patch.object(sys, "argv", arguments + ["--apply"]):
                    install_masterpi_http.main()
                self.assertIn(install_masterpi_http.BEGIN_MARKER, target.read_text())
                self.assertEqual(target.stat().st_mode & 0o777, 0o755)
                backup = target.with_name("MasterPi.py.workcell-http.bak")
                self.assertEqual(backup.read_text(), MASTERPI_SOURCE)
                with patch.object(sys, "argv", arguments + ["--apply"]):
                    install_masterpi_http.main()
                self.assertEqual(backup.read_text(), MASTERPI_SOURCE)


class SerialOwnershipTests(unittest.TestCase):
    def test_proc_scan_finds_multiple_owners_and_device_aliases_once_each(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            device = root / "ttyAMA0"
            device.touch()
            unrelated = root / "unrelated"
            unrelated.touch()
            alias = root / "serial0"
            alias.symlink_to(device)
            processes = root / "proc"
            for pid, name, target in ((733, "MasterPi.py", alias), (2378, "python3", device),
                                      (3000, "other", unrelated)):
                process = processes / str(pid)
                (process / "fd").mkdir(parents=True)
                (process / "comm").write_text(name + "\n")
                (process / "fd" / "3").symlink_to(target)
                (process / "fd" / "4").symlink_to(target)
            (processes / "733" / "fd" / "5").symlink_to(root / "vanished")
            (processes / "net").mkdir()
            self.assertEqual(serial_ownership.serial_port_users(device, processes),
                             [(733, "MasterPi.py"), (2378, "python3")])

    def test_existing_owner_prevents_board_construction(self):
        sdk = types.ModuleType("common.ros_robot_controller_sdk")
        sdk.Board = Mock()
        with patch.dict(sys.modules, {"common.ros_robot_controller_sdk": sdk}):
            with patch("serial_ownership.serial_port_users", return_value=[(733, "MasterPi.py")]):
                with self.assertRaisesRegex(serial_ownership.SerialPortInUseError, "MasterPi.py.*733"):
                    serial_ownership.open_board()
        sdk.Board.assert_not_called()

    def test_unoccupied_port_opens_exactly_the_checked_device(self):
        sdk = types.ModuleType("common.ros_robot_controller_sdk")
        sdk.Board = Mock()
        with patch.dict(sys.modules, {"common.ros_robot_controller_sdk": sdk}):
            with patch("serial_ownership.serial_port_users", return_value=[]) as check:
                self.assertIs(serial_ownership.open_board("/dev/test-uart"), sdk.Board.return_value)
        check.assert_called_once_with("/dev/test-uart")
        sdk.Board.assert_called_once_with(device="/dev/test-uart")

    def test_standalone_reports_conflict_without_starting_http(self):
        error = serial_ownership.SerialPortInUseError("/dev/ttyAMA0 belongs to MasterPi.py (PID 733)")
        with patch.object(sys, "argv", ["command_server.py"]):
            with patch("command_server.open_board", side_effect=error):
                with patch("command_server.HTTPServer") as server, contextlib.redirect_stderr(io.StringIO()) as stderr:
                    with self.assertRaises(SystemExit) as result:
                        command_server.main()
        self.assertEqual(result.exception.code, 2)
        self.assertIn("MasterPi.py (PID 733)", stderr.getvalue())
        server.assert_not_called()


if __name__ == "__main__":
    unittest.main()
