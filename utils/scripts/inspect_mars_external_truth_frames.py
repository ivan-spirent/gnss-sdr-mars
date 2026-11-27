#!/usr/bin/env python3
"""Check internal range, rate, and time consistency of Molli state exports.

This does not transform the export into Mars-centered coordinates.  Its checks
use satellite-minus-receiver states from the same CSV epoch, so they cannot
establish the source origin, axis orientation, or whether the time tag denotes
transmit or receive time.
"""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DATA = REPO_ROOT / "Mars Molli 32 5 min" / "5 minutes IQ 32 SV Molli_scenario_data"
GPS_WEEK_SECONDS = 604800.0


def number(row, field):
    try:
        value = float(row[field])
    except (KeyError, TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def load_motion(path):
    with path.open(newline="", errors="replace") as stream:
        reader = csv.reader(stream)
        metadata = next(reader, None)
        header = next(reader, None)
        if not header:
            raise ValueError(f"missing motion CSV header: {path}")
        rows = {}
        for fields in reader:
            row = dict(zip(header, fields))
            tow_ms = number(row, "TOW_ms")
            if tow_ms is None:
                continue
            rows[round(tow_ms)] = row
    return metadata, rows


def load_satellite(path):
    with path.open(newline="", errors="replace") as stream:
        reader = csv.reader(stream)
        metadata_header = next(reader, None)
        metadata_values = next(reader, None)
        if not metadata_header or not metadata_values:
            raise ValueError(f"missing satellite CSV metadata: {path}")
        metadata = dict(zip(metadata_header, metadata_values))
        next(reader, None)  # Signal group names.
        next(reader, None)  # Signal group definitions.
        header = next(reader, None)
        if not header:
            raise ValueError(f"missing satellite CSV header: {path}")
        rows = []
        seen = set()
        for fields in reader:
            row = dict(zip(header, fields))
            tow_ms = number(row, "TOW_ms")
            prn = number(row, "Sat_PRN")
            if tow_ms is None or prn is None:
                continue
            key = (round(tow_ms), round(prn))
            if key in seen:
                continue
            seen.add(key)
            rows.append(row)
    return metadata, rows


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else math.nan


def percentile(values, fraction):
    if not values:
        return math.nan
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * fraction)]


def analyze(sat_path, motion_path):
    sat_metadata, sat_rows = load_satellite(sat_path)
    _, motion_rows = load_motion(motion_path)

    range_errors = []
    rate_errors = []
    compared = 0
    by_prn = defaultdict(list)
    for sat in sat_rows:
        tow_ms = round(number(sat, "TOW_ms"))
        motion = motion_rows.get(tow_ms)
        if motion is None:
            continue
        sat_pos = [number(sat, f"Sat_Pos_{axis}") for axis in "XYZ"]
        sat_vel = [number(sat, f"Sat_Vel_{axis}") for axis in "XYZ"]
        rx_pos = [number(motion, f"Pos_{axis}") for axis in "XYZ"]
        rx_vel = [number(motion, f"Vel_{axis}") for axis in "XYZ"]
        reported_range = number(sat, "Range")
        reported_rate = number(sat, "Range_rate")
        if any(value is None for value in sat_pos + sat_vel + rx_pos + rx_vel):
            continue

        delta_pos = [sat_pos[i] - rx_pos[i] for i in range(3)]
        delta_vel = [sat_vel[i] - rx_vel[i] for i in range(3)]
        geometric_range = math.sqrt(sum(value * value for value in delta_pos))
        if geometric_range <= 0.0:
            continue
        radial_rate = sum(delta_pos[i] * delta_vel[i] for i in range(3)) / geometric_range
        if reported_range is not None:
            range_errors.append(geometric_range - reported_range)
        if reported_rate is not None:
            rate_errors.append(radial_rate - reported_rate)
        compared += 1
        prn = round(number(sat, "Sat_PRN"))
        by_prn[prn].append((tow_ms, geometric_range, radial_rate, reported_rate))

    gps_time = number(sat_metadata, "GPS Time")
    if gps_time is not None:
        gps_week = math.floor(gps_time / GPS_WEEK_SECONDS)
        gps_tow = gps_time - gps_week * GPS_WEEK_SECONDS
        sample_tows = [round(number(row, "TOW_ms")) / 1000.0 for row in motion_rows.values()]
        first_tow = min(sample_tows) if sample_tows else math.nan
        tow_offset = (first_tow - gps_tow + GPS_WEEK_SECONDS / 2.0) % GPS_WEEK_SECONDS - GPS_WEEK_SECONDS / 2.0
        print(f"metadata GPS Time: {gps_time:.3f} s (GPS week {gps_week}, TOW {gps_tow:.3f} s)")
        print(f"first motion TOW_ms: {first_tow:.3f} s (offset from metadata TOW {tow_offset:+.3f} s)")
    else:
        print("metadata GPS Time: unavailable")

    print(f"matched unique satellite/receiver samples: {compared}")
    if range_errors:
        print(
            "same-tag geometric range minus CSV Range: "
            f"RMS {rms(range_errors):.6f} m, "
            f"median abs {percentile([abs(v) for v in range_errors], 0.5):.6f} m, "
            f"max abs {max(abs(v) for v in range_errors):.6f} m"
        )
    else:
        print("same-tag geometric range check: no comparable rows")
    if rate_errors:
        print(
            "same-tag relative-velocity radial rate minus CSV Range_rate: "
            f"RMS {rms(rate_errors):.6f} m/s, "
            f"median abs {percentile([abs(v) for v in rate_errors], 0.5):.6f} m/s, "
            f"max abs {max(abs(v) for v in rate_errors):.6f} m/s"
        )
    else:
        print("same-tag range-rate check: no comparable rows")

    finite_difference_errors = []
    for samples in by_prn.values():
        samples.sort(key=lambda item: item[0])
        for current, following in zip(samples, samples[1:]):
            delta_t = (following[0] - current[0]) / 1000.0
            if delta_t <= 0.0 or delta_t > 2.0:
                continue
            finite_difference_rate = (following[1] - current[1]) / delta_t
            reported_rate = current[3]
            if reported_rate is not None:
                finite_difference_errors.append(finite_difference_rate - reported_rate)
    if finite_difference_errors:
        print(
            "forward difference of same-tag geometric range minus CSV Range_rate: "
            f"RMS {rms(finite_difference_errors):.6f} m/s, "
            f"median abs {percentile([abs(v) for v in finite_difference_errors], 0.5):.6f} m/s, "
            f"max abs {max(abs(v) for v in finite_difference_errors):.6f} m/s"
        )
    else:
        print("finite-difference range-rate check: no adjacent comparable rows")

    print("source frame/origin and transmit-versus-receive time-tag meaning: not established by these checks")
    print("position scale is consistent with metres from the range comparison; velocity units/frame are not validated by this check")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--satellite",
        type=Path,
        default=DEFAULT_DATA / "sat_data_V1A1.csv",
        help="satellite state CSV (default: Molli scenario export)",
    )
    parser.add_argument(
        "--motion",
        type=Path,
        default=DEFAULT_DATA / "motion_V1.csv",
        help="receiver motion CSV (default: Molli scenario export)",
    )
    args = parser.parse_args()
    analyze(args.satellite, args.motion)


if __name__ == "__main__":
    main()
