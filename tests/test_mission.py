"""Mission control regression tests using fake MAVLink messages and I/O mocks."""
from contextlib import redirect_stderr
import io
import time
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

    def set_navigation(self, mode="GUIDED"):
        self.vehicle._target = (1, 1)
        self.vehicle._last_rx = self.vehicle._last_heartbeat = self.vehicle._last_position = time.monotonic()
        self.vehicle.tel.mode = mode
        self.vehicle.tel.armed = True
        self.vehicle.tel.lat = -35.0
        self.vehicle.tel.lon = 149.0
        self.vehicle.tel.alt_rel = 5.0

    def test_numeric_cli_validation(self):
        positive = ("--connect-timeout", "--takeoff-alt", "--wp-radius", "--wp-alt-tolerance", "--loiter-radius", "--wp-timeout",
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
        self.set_navigation("LOITER")
        self.vehicle._drain = Mock(side_effect=KeyboardInterrupt)
        self.vehicle._send_rc_override = Mock()
        with self.assertRaises(KeyboardInterrupt):
            self.vehicle._hold_loiter(2)
        self.vehicle._send_rc_override.assert_called_once_with(RC_OVERRIDE_RELEASE)

    def test_unrelated_or_bad_packets_do_not_refresh_link(self):
        self.set_navigation()
        old = time.monotonic() - 10
        self.vehicle._last_rx = self.vehicle._last_heartbeat = self.vehicle._last_position = old
        self.vehicle.master.recv_match.side_effect = [message("BAD_DATA", 1, 1),
                                                        message("GPS_RAW_INT", 2, 1), None]
        self.vehicle._drain()
        self.assertFalse(self.vehicle.link_alive())
        self.assertFalse(self.vehicle.heartbeat_fresh())
        self.assertFalse(self.vehicle.position_fresh())
        self.assertEqual(self.vehicle._last_rx, old)
        self.vehicle._handle(message("GPS_RAW_INT", 1, 1, fix_type=3, satellites_visible=12, eph=100))
        self.assertTrue(self.vehicle.link_alive())
        self.assertFalse(self.vehicle.heartbeat_fresh())
        self.assertFalse(self.vehicle.position_fresh())

    def test_waypoint_requires_altitude_as_well_as_horizontal_position(self):
        self.set_navigation()
        self.vehicle.tel.alt_rel = 3.0

        def check_condition(condition, *_args, **_kwargs):
            self.assertFalse(condition())
            self.vehicle.tel.alt_rel = 5.25
            self.assertTrue(condition())
            return True

        self.vehicle._await = Mock(side_effect=check_condition)
        self.assertTrue(self.vehicle.goto(-35.0, 149.0, 5.0, 1, 1, "wp1"))

    def test_stale_navigation_prevents_waypoint_completion(self):
        self.set_navigation()
        self.vehicle._last_position = time.monotonic() - 10
        with self.assertRaisesRegex(MissionError, "position is stale"):
            self.vehicle.goto(-35.0, 149.0, 5.0, 1, 1, "wp1")
        self.vehicle._last_position = time.monotonic()
        self.vehicle._last_heartbeat = time.monotonic() - 10
        with self.assertRaisesRegex(MissionError, "heartbeat is stale"):
            self.vehicle.goto(-35.0, 149.0, 5.0, 1, 1, "wp1")

    def test_loiter_detects_altitude_deviation(self):
        self.set_navigation("LOITER")
        self.vehicle._drain = Mock(side_effect=lambda: setattr(self.vehicle.tel, "alt_rel", 4))
        self.vehicle._send_rc_override = Mock()
        with self.assertRaisesRegex(MissionError, "LOITER envelope exceeded"):
            self.vehicle._hold_loiter(2)
        self.vehicle._send_rc_override.assert_called_once_with(RC_OVERRIDE_RELEASE)

    def test_loiter_detects_horizontal_drift(self):
        self.set_navigation("LOITER")
        self.vehicle._drain = Mock(side_effect=lambda: setattr(self.vehicle.tel, "lat", -34.9999))
        self.vehicle._send_rc_override = Mock()
        with self.assertRaisesRegex(MissionError, "LOITER envelope exceeded"):
            self.vehicle._hold_loiter(2)
        self.vehicle._send_rc_override.assert_called_once_with(RC_OVERRIDE_RELEASE)

    def test_landing_requires_fresh_disarm_heartbeat(self):
        self.set_navigation("LAND")
        self.vehicle.tel.armed = False
        self.vehicle._last_heartbeat = time.monotonic() - 10
        self.vehicle.set_mode = Mock()

        def check_condition(condition, *_args, **_kwargs):
            self.assertFalse(condition())
            self.vehicle._last_heartbeat = time.monotonic()
            self.assertTrue(condition())
            return True

        self.vehicle._await = Mock(side_effect=check_condition)
        self.vehicle.finish()

    def test_closed_logger_does_not_write_during_abort(self):
        self.vehicle._csv_file = Mock()
        writer = self.vehicle._csv = Mock()
        self.vehicle.close()
        self.vehicle._maybe_log(time.monotonic())
        writer.writerow.assert_not_called()

    def test_mode_change_does_not_reselect_guided(self):
        self.vehicle.tel.mode = "RTL"
        self.vehicle.waypoints = [(0, 0, 5)]
        self.vehicle.set_mode = Mock()
        with self.assertRaisesRegex(MissionError, "mode changed"):
            self.vehicle.fly_waypoints()
        self.vehicle.set_mode.assert_not_called()

    def test_abort_respects_operator_mode_and_stale_heartbeat(self):
        self.set_navigation("BRAKE")
        self.vehicle._send_mode = Mock()
        self.vehicle.abort()
        self.vehicle._send_mode.assert_not_called()
        self.vehicle.tel.mode = "GUIDED"
        self.vehicle._last_heartbeat = time.monotonic() - 10
        self.vehicle.abort()
        self.vehicle._send_mode.assert_not_called()
