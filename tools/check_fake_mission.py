"""Run one short mission against the loopback-only fake MAVLink vehicle."""
import argparse
import csv
from pathlib import Path
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]


def local_ports():
    # Hold both ports until the numbers are assigned so they cannot coincide.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as first:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as second:
            first.bind(("127.0.0.1", 0))
            second.bind(("127.0.0.1", 0))
            return first.getsockname()[1], second.getsockname()[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--loiter-fault", action="store_true",
                        help="inject loss of RC override and verify mission failure")
    args = parser.parse_args()
    vehicle_port, client_port = local_ports()
    with TemporaryDirectory() as directory:
        directory = Path(directory)
        trace = directory / "mission.csv"
        vehicle_log = directory / "vehicle.log"
        with vehicle_log.open("w", encoding="utf-8") as log:
            vehicle_command = [sys.executable, str(ROOT / "tools/fake_sitl.py"),
                               "--bind", f"127.0.0.1:{vehicle_port}",
                               "--out", f"127.0.0.1:{client_port}",
                               "--lock-seconds", "0.5"]
            if args.loiter_fault:
                vehicle_command.append("--ignore-rc-override")
            vehicle = subprocess.Popen(
                vehicle_command,
                stdout=log, stderr=subprocess.STDOUT, cwd=ROOT,
            )
            try:
                mission = subprocess.run(
                    [sys.executable, str(ROOT / "sitl_mission.py"),
                     "--connect", f"udpin:127.0.0.1:{client_port}",
                     "--connect-timeout", "12", "--ready-timeout", "12",
                     "--takeoff-alt", "2", "--takeoff-timeout", "12",
                     "--waypoints", "3,0;3,3;0,3", "--wp-radius", "0.8",
                     "--wp-timeout", "12", "--loiter-seconds", "2",
                     "--end-action", "land", "--end-timeout", "15",
                     "--log-csv", str(trace)],
                    cwd=ROOT, capture_output=True, text=True, timeout=100,
                )
            finally:
                vehicle.terminate()
                try:
                    vehicle.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    vehicle.kill()
                    vehicle.wait(timeout=5)
        print(vehicle_log.read_text(encoding="utf-8"))
        print(mission.stdout)
        if args.loiter_fault:
            if mission.returncode != 1 or "LOITER envelope exceeded" not in mission.stdout:
                raise RuntimeError(f"Expected the LOITER fault to fail the mission: {mission.stderr}")
            if "landed and disarmed" in mission.stdout:
                raise RuntimeError("Faulted mission reported successful completion.")
            print("Verified fake LOITER override loss: mission rejected altitude deviation.")
            return
        if mission.returncode:
            raise RuntimeError(f"Mission exited {mission.returncode}: {mission.stderr}")
        if "all waypoints reached" not in mission.stdout or "landed and disarmed" not in mission.stdout:
            raise RuntimeError("Mission did not confirm all waypoints and automatic disarm.")
        with trace.open(newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        modes = {row["mode"] for row in rows}
        if not {"GUIDED", "LOITER", "LAND"}.issubset(modes):
            raise RuntimeError(f"Telemetry missing mission phases: {modes}")
        hold = [float(row["alt_rel_m"]) for row in rows
                if row["mode"] == "LOITER" and row["alt_rel_m"]]
        if not hold or not all(1.5 <= altitude <= 2.5 for altitude in hold):
            raise RuntimeError(f"Fake vehicle hold altitude outside expected range: {hold}")
        print(f"Verified fake mission: {len(rows)} telemetry rows and {len(hold)} LOITER samples.")


if __name__ == "__main__":
    main()
