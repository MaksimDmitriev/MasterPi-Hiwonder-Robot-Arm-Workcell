import unittest
from unittest.mock import Mock, patch

from robot_kinematics import ArmCoordinate, MasterPiKinematics, UnreachableCoordinateError, position_from_pulses


class PositionReadbackTests(unittest.TestCase):
    def setUp(self):
        self.ranges = {servo: (500, 2500, 0, 180) for servo in (3, 4, 5, 6)}
        self.links = {"L1": 9.3, "L2": 6.5, "L3": 6.2, "L4": 10.0}
        self.deviations = {str(servo): 0 for servo in (3, 4, 5, 6)}

    def position(self, pulses):
        return position_from_pulses(pulses, self.ranges, self.links, self.deviations)

    def test_vertical_arm_height_uses_sdk_link_lengths(self):
        self.assertEqual(self.position({3: 1500, 4: 1500, 5: 1500, 6: 1500}),
                         {"x": 0.0, "y": 0.0, "z": 32.0})

    def test_horizontal_arm_points_forward_at_center_base_pulse(self):
        self.assertEqual(self.position({3: 1500, 4: 1500, 5: 2500, 6: 1500}),
                         {"x": 0.0, "y": 22.7, "z": 9.3})

    def test_base_rotation_changes_x_and_y(self):
        self.assertEqual(self.position({3: 1500, 4: 1500, 5: 2500, 6: 500}),
                         {"x": 22.7, "y": 0.0, "z": 9.3})

    def test_elbow_and_wrist_use_relative_angles(self):
        self.assertEqual(self.position({3: 1500, 4: 2500, 5: 1500, 6: 1500}),
                         {"x": 0.0, "y": 16.2, "z": 15.8})

    def test_servo_deviations_are_removed_before_forward_kinematics(self):
        self.deviations = {"3": 20, "4": -30, "5": 40, "6": -50}
        self.assertEqual(self.position({3: 1520, 4: 1470, 5: 1540, 6: 1450}),
                         {"x": 0.0, "y": 0.0, "z": 32.0})

    def test_custom_sdk_servo_ranges_are_used(self):
        self.ranges = {servo: (1000, 2000, 0, 180) for servo in (3, 4, 5, 6)}
        self.assertEqual(self.position({3: 1500, 4: 1500, 5: 2000, 6: 1500}),
                         {"x": 0.0, "y": 22.7, "z": 9.3})

    def test_non_finite_geometry_is_rejected(self):
        self.links["L1"] = float("nan")
        with self.assertRaises(ValueError):
            self.position({3: 1500, 4: 1500, 5: 1500, 6: 1500})


class MoveToTests(unittest.TestCase):
    def setUp(self):
        self.kinematics = MasterPiKinematics.__new__(MasterPiKinematics)
        self.kinematics.arm = Mock()
        self.kinematics.arm.setPitchRangeMoving.return_value = ({}, -90, 3000)

    @patch("robot_kinematics.time.sleep")
    def test_move_to_matches_dashboard_pitch_defaults_and_explicit_duration(self, sleep):
        self.kinematics.move_to(ArmCoordinate(-5.5, 0, 18.25), move_time_ms=3000)
        self.kinematics.arm.setPitchRangeMoving.assert_called_once_with((-5.5, 0, 18.25), -90, -90, 0, 3000)

    @patch("robot_kinematics.time.sleep")
    def test_move_to_waits_for_sdk_reported_movement_duration(self, sleep):
        self.kinematics.move_to(ArmCoordinate(0, 6, 18), move_time_ms=3000)
        sleep.assert_called_once_with(3.0)

    @patch("robot_kinematics.time.sleep")
    def test_unreachable_coordinate_is_reported(self, sleep):
        self.kinematics.arm.setPitchRangeMoving.return_value = False
        with self.assertRaises(UnreachableCoordinateError):
            self.kinematics.move_to(ArmCoordinate(1000, 0, 0))

    @patch("robot_kinematics.time.sleep")
    def test_unreachable_coordinate_does_not_wait(self, sleep):
        self.kinematics.arm.setPitchRangeMoving.return_value = False
        try:
            self.kinematics.move_to(ArmCoordinate(1000, 0, 0))
        except UnreachableCoordinateError:
            pass
        sleep.assert_not_called()
