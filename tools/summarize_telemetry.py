"""Summarize a recorded SITL CSV offline; no vehicle connection is made."""
import argparse
import csv
import json
from statistics import mean


def summarize(path):
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    required = {"mode", "alt_rel_m", "t_rel_s"}
    if not rows or not required.issubset(rows[0]):
        raise ValueError("Expected a nonempty SITL telemetry CSV.")
    loiter = [float(row["alt_rel_m"]) for row in rows
              if row["mode"] == "LOITER" and row["alt_rel_m"]]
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
