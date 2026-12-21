"""Summarize a recorded SITL CSV offline; no vehicle connection is made."""
import argparse
import csv
import json
from math import isfinite
from statistics import mean


def summarize(path):
    required = {"mode", "alt_rel_m", "t_rel_s"}
    samples = 0
    loiter = []
    previous_elapsed = None
    with open(path, newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle, strict=True)
        header = next(reader, None)
        if not header or not required.issubset(header) or len(set(header)) != len(header):
            raise ValueError("Expected a SITL telemetry CSV with unique required columns.")
        mode_index = header.index("mode")
        altitude_index = header.index("alt_rel_m")
        time_index = header.index("t_rel_s")
        for row in reader:
            line = reader.line_num
            if len(row) != len(header):
                raise ValueError(f"Unexpected column count on CSV record {line}.")
            try:
                elapsed = float(row[time_index])
            except ValueError as exc:
                raise ValueError(f"Invalid elapsed time on CSV record {line}.") from exc
            if not isfinite(elapsed) or elapsed < 0:
                raise ValueError(f"Invalid elapsed time on CSV record {line}.")
            if previous_elapsed is not None and elapsed < previous_elapsed:
                raise ValueError(f"Elapsed time went backwards on CSV record {line}.")
            previous_elapsed = elapsed
            samples += 1
            if row[mode_index] != "LOITER":
                continue
            try:
                altitude = float(row[altitude_index])
            except ValueError as exc:
                raise ValueError(f"Invalid LOITER altitude on CSV record {line}.") from exc
            if not isfinite(altitude):
                raise ValueError(f"Non-finite LOITER altitude on CSV record {line}.")
            loiter.append(altitude)
    if not samples:
        raise ValueError("Expected a nonempty SITL telemetry CSV.")
    return {
        "samples": samples,
        "loiter_samples": len(loiter),
        "loiter_min_alt_m": min(loiter) if loiter else None,
        "loiter_mean_alt_m": mean(loiter) if loiter else None,
        "loiter_max_alt_m": max(loiter) if loiter else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv")
    args = parser.parse_args()
    try:
        result = summarize(args.csv)
    except (OSError, ValueError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
