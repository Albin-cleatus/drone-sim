"""Summarize a recorded SITL CSV offline; no vehicle connection is made."""
import argparse
import csv
import json
from math import isfinite
from statistics import mean


def summarize(path):
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    required = {"mode", "alt_rel_m", "t_rel_s"}
    if not rows or not required.issubset(rows[0]):
        raise ValueError("Expected a nonempty SITL telemetry CSV.")
    loiter = []
    for line, row in enumerate(rows, start=2):
        if row["mode"] != "LOITER" or not row["alt_rel_m"]:
            continue
        try:
            altitude = float(row["alt_rel_m"])
        except ValueError as exc:
            raise ValueError(f"Invalid LOITER altitude on CSV record {line}.") from exc
        if not isfinite(altitude):
            raise ValueError(f"Non-finite LOITER altitude on CSV record {line}.")
        loiter.append(altitude)
    return {
        "samples": len(rows),
        "loiter_samples": len(loiter),
        "loiter_min_alt_m": min(loiter) if loiter else None,
        "loiter_mean_alt_m": mean(loiter) if loiter else None,
        "loiter_max_alt_m": max(loiter) if loiter else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv")
    args = parser.parse_args()
    print(json.dumps(summarize(args.csv), indent=2))


if __name__ == "__main__":
    main()
