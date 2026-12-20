"""Mission control regression tests using fake MAVLink messages and I/O mocks."""
from contextlib import redirect_stderr
import io
import unittest
from unittest.mock import Mock

from pymavlink import mavutil
from sitl_mission import MissionError, RC_OVERRIDE_RELEASE, SitlVehicle, fmt, parse_args


ML = mavutil.mavlink


def message(kind, system, component, **fields):
    msg = Mock(**fields)
    msg.get_type.return_value = kind
    msg.get_srcSystem.return_value = system
    msg.get_srcComponent.return_value = component
    return msg


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.vehicle = SitlVehicle(parse_args(["--loiter-seconds", "0"]))
        self.vehicle.master = Mock()
        self.vehicle.master.mode_mapping.return_value = {}

    def test_numeric_cli_validation(self):
        positive = ("--connect-timeout", "--takeoff-alt", "--wp-radius", "--wp-timeout",
                    "--takeoff-timeout", "--ready-timeout", "--end-timeout", "--log-hz")
        for flag in positive:
            for value in ("nan", "inf", "-inf", "0", "-1"):
                with self.subTest(flag=flag, value=value), redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as exc:
                        parse_args([f"{flag}={value}"])
                    self.assertEqual(exc.exception.code, 2)
        for flag, value in (("--loiter-seconds", "nan"), ("--loiter-seconds", "-1"),
                            ("--waypoints", "nan,1"), ("--waypoints", "1,inf")):
            with self.subTest(flag=flag), redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    parse_args([f"{flag}={value}"])
        self.assertEqual(parse_args(["--loiter-seconds", "0"]).loiter_seconds, 0)
        self.assertEqual(fmt(float("inf")), "")

    def test_only_selected_autopilot_updates_state(self):
        heartbeat = dict(autopilot=ML.MAV_AUTOPILOT_ARDUPILOTMEGA,
                         type=ML.MAV_TYPE_QUADROTOR, custom_mode=4,
                         base_mode=ML.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)
        self.vehicle._handle(message("HEARTBEAT", 255, 190, autopilot=ML.MAV_AUTOPILOT_INVALID))
        self.assertIsNone(self.vehicle._target)
        self.vehicle._handle(message("HEARTBEAT", 1, 1, **heartbeat))
        self.assertEqual(self.vehicle._targets(), (1, 1))
        self.vehicle._handle(message("GPS_RAW_INT", 2, 1, fix_type=3, satellites_visible=12, eph=100))
        self.assertEqual(self.vehicle.tel.gps_fix, 0)
        self.vehicle._handle(message("GPS_RAW_INT", 1, 1, fix_type=3, satellites_visible=12, eph=100))
        self.assertEqual(self.vehicle.tel.gps_fix, 3)
        heartbeat["base_mode"] |= ML.MAV_MODE_FLAG_SAFETY_ARMED
        self.vehicle._handle(message("HEARTBEAT", 2, 1, **heartbeat))
        self.assertFalse(self.vehicle.tel.armed)

    def test_finish_timeout_is_failure(self):
        self.vehicle.tel.armed = True
        self.vehicle.set_mode = Mock()
        self.vehicle._await = Mock(return_value=False)
        with self.assertRaisesRegex(MissionError, "did not confirm automatic disarm"):
            self.vehicle.finish()
        self.vehicle.master.mav.command_long_send.assert_not_called()

    def test_failed_waypoint_not_counted_as_reached(self):
        self.vehicle.tel.mode = "GUIDED"
        self.vehicle.waypoints = [(0, 0, 5), (1, 1, 5)]
        self.vehicle.goto = Mock(side_effect=[True, MissionError("timeout")])
        with self.assertRaises(MissionError):
            self.vehicle.fly_waypoints()
        self.assertEqual(self.vehicle.wp_index, 2)
        self.assertEqual(self.vehicle.waypoints_reached, 1)

    def test_loiter_releases_override_on_interruption(self):
        self.vehicle.tel.mode = "LOITER"
        self.vehicle.tel.armed = True
        self.vehicle._drain = Mock(side_effect=KeyboardInterrupt)
        self.vehicle._send_rc_override = Mock()
        with self.assertRaises(KeyboardInterrupt):
            self.vehicle._hold_loiter(2)
        self.vehicle._send_rc_override.assert_called_once_with(RC_OVERRIDE_RELEASE)

    def test_mode_change_does_not_reselect_guided(self):
        self.vehicle.tel.mode = "RTL"
        self.vehicle.waypoints = [(0, 0, 5)]
        self.vehicle.set_mode = Mock()
        with self.assertRaisesRegex(MissionError, "mode changed"):
            self.vehicle.fly_waypoints()
        self.vehicle.set_mode.assert_not_called()
