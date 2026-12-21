"""Headless regression coverage of keyboard teleoperation and MAVLink guards."""
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from pymavlink import mavutil
from sitl_mission import MissionError, SitlVehicle
from teleop_keyboard import (KeyboardControls, VELOCITY_MASK, main, parse_args,
                             run_teleop, send_velocity, velocity_for_keys)


class TeleopTests(unittest.TestCase):
    def test_key_state_and_brake(self):
        controls = KeyboardControls()
        controls.on_press(SimpleNamespace(char="W"))
        controls.on_press(SimpleNamespace(name="up"))
        controls.on_press(SimpleNamespace(name="right"))
        self.assertEqual(controls.velocity(), (2.5, 0, -1, 0.5))
        controls.on_press(SimpleNamespace(name="space"))
        self.assertEqual(controls.velocity(), (0, 0, 0, 0))
        controls.on_release(SimpleNamespace(name="space"))
        controls.on_release(SimpleNamespace(char="w"))
        self.assertEqual(controls.velocity(), (0, 0, -1, 0.5))
        self.assertEqual(velocity_for_keys({"a", "d", "up", "down", "w", "s", "left", "right"}),
                         (0, 0, 0, 0))
        self.assertFalse(controls.on_press(SimpleNamespace(name="esc")))
        self.assertTrue(controls.stop_requested.is_set())

    def test_selected_target_and_navigation_guard(self):
        vehicle = SitlVehicle(parse_args([]))
        vehicle.master = Mock()
        vehicle._target = (42, 1)
        vehicle._last_heartbeat = vehicle._last_position = time.monotonic()
        vehicle.tel.armed = True
        vehicle.tel.mode = "GUIDED"
        send_velocity(vehicle, 2.5, 0, -1, 0.5)
        sent = vehicle.master.mav.set_position_target_local_ned_send
        args = sent.call_args.args
        self.assertEqual(args[1:], (42, 1, mavutil.mavlink.MAV_FRAME_BODY_NED,
                                   VELOCITY_MASK, 0, 0, 0, 2.5, 0, -1, 0, 0, 0, 0, 0.5))
        for changed in ("heartbeat", "position", "mode", "armed"):
            with self.subTest(changed=changed):
                sent.reset_mock()
                vehicle._last_heartbeat = vehicle._last_position = time.monotonic()
                vehicle.tel.armed = True
                vehicle.tel.mode = "GUIDED"
                if changed == "heartbeat":
                    vehicle._last_heartbeat -= 10
                elif changed == "position":
                    vehicle._last_position -= 10
                elif changed == "mode":
                    vehicle.tel.mode = "LOITER"
                else:
                    vehicle.tel.armed = False
                with self.assertRaises(MissionError):
                    send_velocity(vehicle, 1, 0, 0, 0)
                sent.assert_not_called()

    def test_escape_ends_with_zero_setpoint_and_confirmed_landing(self):
        vehicle = Mock(args=parse_args([]))
        vehicle._targets.return_value = (1, 1)
        listener = Mock()

        def factory(on_press, on_release):
            listener.start.side_effect = lambda: on_press(SimpleNamespace(char="w"))
            vehicle._pump_for.side_effect = lambda _: on_press(SimpleNamespace(name="esc"))
            return listener

        run_teleop(vehicle, factory)
        vehicle.connect.assert_called_once()
        vehicle._wait_ready.assert_called_once()
        vehicle.set_mode.assert_called_once_with("GUIDED")
        vehicle.arm.assert_called_once()
        vehicle.takeoff.assert_called_once_with(3, 60)
        listener.stop.assert_called_once()
        vehicle.finish.assert_called_once()
        sent = vehicle.master.mav.set_position_target_local_ned_send.call_args_list
        self.assertEqual(len(sent), 2)
        self.assertEqual(sent[0].args[8:11], (2.5, 0, 0))
        self.assertEqual(sent[1].args[8:11], (0, 0, 0))

    def test_unexpected_listener_exit_refuses_setpoints_and_landing_claim(self):
        vehicle = Mock(args=parse_args([]))
        listener = Mock()
        listener.is_alive.return_value = False
        with self.assertRaisesRegex(MissionError, "listener stopped"):
            run_teleop(vehicle, lambda **_: listener)
        listener.stop.assert_called_once()
        vehicle.master.mav.set_position_target_local_ned_send.assert_not_called()
        vehicle.finish.assert_not_called()

    def test_main_aborts_and_closes_on_teleop_failure(self):
        keyboard = SimpleNamespace(Listener=Mock())
        vehicle = Mock()
        with patch.dict("sys.modules", {"pynput": SimpleNamespace(keyboard=keyboard)}), \
                patch("teleop_keyboard.SitlVehicle", return_value=vehicle), \
                patch("teleop_keyboard.run_teleop", side_effect=RuntimeError("keyboard failure")):
            self.assertEqual(main([]), 1)
        vehicle.abort.assert_called_once()
        vehicle.close.assert_called_once()
        vehicle.master.close.assert_called_once()
