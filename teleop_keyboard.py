"""Interactive keyboard teleoperation for ArduPilot SITL on a local simulator."""
import argparse
import sys
import threading
from pymavlink import mavutil
from sitl_mission import MissionError, SitlVehicle, log, positive_float

VELOCITY_XY = 2.5
VELOCITY_Z = 1.0
YAW_RATE = 0.5
# Ignore position, acceleration and yaw; command velocity and yaw rate.
VELOCITY_MASK = 0b0000010111000111
KEYS = frozenset(("w", "s", "a", "d", "up", "down", "left", "right", "space"))


def velocity_for_keys(keys):
    """Translate a snapshot of held keys to body-frame NED velocity and yaw rate."""
    if "space" in keys:
        return (0.0, 0.0, 0.0, 0.0)
    return (
        VELOCITY_XY * (("w" in keys) - ("s" in keys)),
        VELOCITY_XY * (("d" in keys) - ("a" in keys)),
        VELOCITY_Z * (("down" in keys) - ("up" in keys)),
        YAW_RATE * (("right" in keys) - ("left" in keys)),
    )


class KeyboardControls:
    """Thread-safe key state shared by the listener and MAVLink loop."""
    def __init__(self):
        self._keys = set()
        self._lock = threading.Lock()
        self.stop_requested = threading.Event()

    @staticmethod
    def _name(key):
        char = getattr(key, "char", None)
        return char.lower() if isinstance(char, str) else getattr(key, "name", None)

    def on_press(self, key):
        name = self._name(key)
        if name == "esc":
            self.stop_requested.set()
            return False
        if name in KEYS:
            with self._lock:
                self._keys.add(name)

    def on_release(self, key):
        with self._lock:
            self._keys.discard(self._name(key))

    def velocity(self):
        with self._lock:
            return velocity_for_keys(self._keys)


def send_velocity(vehicle, vx, vy, vz, yaw_rate):
    """Send a setpoint only to the selected vehicle with fresh armed-GUIDED state."""
    vehicle._require_navigation("GUIDED")
    ts, tc = vehicle._targets()
    vehicle.master.mav.set_position_target_local_ned_send(
        vehicle._boot_ms(), ts, tc, mavutil.mavlink.MAV_FRAME_BODY_NED,
        VELOCITY_MASK, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate,
    )


def run_teleop(vehicle, listener_factory):
    """Use the mission driver's selected-source readiness and landing checks."""
    controls = KeyboardControls()
    listener = listener_factory(on_press=controls.on_press, on_release=controls.on_release)
    vehicle.connect()
    vehicle._wait_ready()
    vehicle.set_mode("GUIDED")
    vehicle.arm()
    vehicle.takeoff(vehicle.args.takeoff_alt, vehicle.args.takeoff_timeout)
    log("airborne: W/A/S/D move, arrows climb/descend/yaw, space hover, Esc land")
    try:
        listener.start()
        while not controls.stop_requested.is_set():
            if not listener.is_alive():
                raise MissionError("keyboard listener stopped unexpectedly")
            vehicle._pump()
            if controls.stop_requested.is_set():
                break
            send_velocity(vehicle, *controls.velocity())
            # Service MAVLink while waiting rather than sending stale commands.
            vehicle._pump_for(0.1)
    finally:
        listener.stop()
    vehicle._pump()
    send_velocity(vehicle, 0, 0, 0, 0)
    vehicle.finish()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connect", default="udpin:127.0.0.1:14550", help="SITL MAVLink endpoint")
    parser.add_argument("--connect-timeout", type=positive_float, default=60.0)
    parser.add_argument("--ready-timeout", type=positive_float, default=180.0)
    parser.add_argument("--takeoff-alt", type=positive_float, default=3.0)
    parser.add_argument("--takeoff-timeout", type=positive_float, default=60.0)
    parser.add_argument("--end-timeout", type=positive_float, default=180.0)
    parser.set_defaults(no_stream_setup=False, skip_arming_checks=False,
                        loiter_seconds=0.0, end_action="land")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    # Lazy import lets regression tests and --help run without a keyboard/display.
    try:
        from pynput import keyboard
    except ImportError as exc:
        log(f"keyboard backend unavailable: {exc}", "err")
        return 1
    vehicle = SitlVehicle(args)
    try:
        run_teleop(vehicle, keyboard.Listener)
    except KeyboardInterrupt:
        log("interrupted", "warn")
        vehicle.abort()
        return 130
    except Exception as exc:
        log(f"teleoperation failed: {exc}", "err")
        vehicle.abort()
        return 1
    finally:
        vehicle.close()
        if vehicle.master is not None:
            vehicle.master.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
