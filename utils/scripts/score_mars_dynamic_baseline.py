#!/usr/bin/env python3
"""Score a Mars Molli RTKLIB replay over a GPS-TOW window."""

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path


MARS_EQUATORIAL_RADIUS_M = 3_396_190.0
MARS_POLAR_RADIUS_M = 3_376_200.0
REFERENCE = {
    "external-states": {"position_3d_rms_m": 7.178},
    "fitted-broadcast": {"position_3d_rms_m": 24.862},
}
REFERENCE_EPOCHS = 326
REFERENCE_RESIDUALS = 2520


def percentile(values, pct):
    ordered = sorted(values)
    if not ordered:
        return None
    index = (len(ordered) - 1) * pct / 100.0
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] * (upper - index) + ordered[upper] * (index - lower)


def mean(values):
    return sum(values) / len(values) if values else None


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else None


def mars_ecef(lat_deg, lon_deg, height_m):
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    a = MARS_EQUATORIAL_RADIUS_M
    b = MARS_POLAR_RADIUS_M
    eccentricity_squared = 1.0 - (b * b) / (a * a)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    prime_vertical_radius = a / math.sqrt(1.0 - eccentricity_squared * sin_lat * sin_lat)
    return (
        (prime_vertical_radius + height_m) * cos_lat * math.cos(lon),
        (prime_vertical_radius + height_m) * cos_lat * math.sin(lon),
        (prime_vertical_radius * (1.0 - eccentricity_squared) + height_m) * sin_lat,
    )


def score(csv_path, mode, start_tow_s, window_s):
    truth_ecef = mars_ecef(0.0, 0.0, 0.0)
    start_rx_time_ms = round(start_tow_s * 1000.0)
    end_rx_time_ms = round((start_tow_s + window_s) * 1000.0)
    epochs = {}
    with Path(csv_path).open(newline="", encoding="utf-8") as metrics_file:
        reader = csv.DictReader(metrics_file)
        required = {
            "rx_time_ms", "gps_tow_s", "solution_status", "lat_deg", "lon_deg",
            "height_m", "clock_bias_s", "sat", "used", "pseudorange_residual_m",
        }
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise ValueError(f"metrics CSV is missing columns: {', '.join(sorted(missing))}")

        for row in reader:
            tow_s = float(row["gps_tow_s"])
            rx_time_ms = int(row["rx_time_ms"])
            if rx_time_ms < start_rx_time_ms or rx_time_ms > end_rx_time_ms:
                continue
            if int(row["solution_status"]) <= 0:
                continue

            epoch = epochs.setdefault(
                row["rx_time_ms"],
                {
                    "rx_time_ms": rx_time_ms,
                    "tow_s": tow_s,
                    "lat_deg": float(row["lat_deg"]),
                    "lon_deg": float(row["lon_deg"]),
                    "height_m": float(row["height_m"]),
                    "clock_bias_s": float(row["clock_bias_s"]),
                    "used_satellites": set(),
                    "residuals_m": [],
                },
            )
            if int(row["used"]) == 1:
                if row["sat"] not in epoch["used_satellites"]:
                    epoch["used_satellites"].add(row["sat"])
                    epoch["residuals_m"].append(float(row["pseudorange_residual_m"]))

    fixes = []
    for epoch in epochs.values():
        if len(epoch["used_satellites"]) < 4:
            continue
        position = mars_ecef(epoch["lat_deg"], epoch["lon_deg"], epoch["height_m"])
        error_3d_m = math.sqrt(sum((value - truth) ** 2 for value, truth in zip(position, truth_ecef)))
        fixes.append({**epoch, "error_3d_m": error_3d_m})

    fixes.sort(key=lambda fix: fix["tow_s"])
    if not fixes:
        raise ValueError("no valid fixes found inside the requested GPS-TOW window")

    residual_rms = [rms(fix["residuals_m"]) for fix in fixes if fix["residuals_m"]]
    position_errors = [fix["error_3d_m"] for fix in fixes]
    vertical_errors = [abs(fix["height_m"]) for fix in fixes]
    residual_count = sum(len(fix["residuals_m"]) for fix in fixes)
    reference = {
        "epoch_count": REFERENCE_EPOCHS,
        "used_satellite_residual_count": REFERENCE_RESIDUALS,
        **REFERENCE[mode],
    }
    measured_rms = rms(position_errors)

    return {
        "mode": mode,
        "window": {
            "start_gps_tow_s": start_tow_s,
            "duration_s": window_s,
            "start_rx_time_ms": start_rx_time_ms,
            "end_rx_time_ms": end_rx_time_ms,
            "end_inclusive": True,
        },
        "run": {
            "epoch_count": len(fixes),
            "used_satellite_residual_count": residual_count,
            "first_fix_rx_time_ms": fixes[0]["rx_time_ms"],
            "last_fix_rx_time_ms": fixes[-1]["rx_time_ms"],
            "first_fix_gps_tow_s": fixes[0]["tow_s"],
            "last_fix_gps_tow_s": fixes[-1]["tow_s"],
            "time_to_first_fix_s": (fixes[0]["rx_time_ms"] - start_rx_time_ms) / 1000.0,
            "satellites_per_fix_min": min(len(fix["used_satellites"]) for fix in fixes),
            "satellites_per_fix_max": max(len(fix["used_satellites"]) for fix in fixes),
        },
        "metrics": {
            "position_3d_error_rms_m": measured_rms,
            "position_3d_error_95_m": percentile(position_errors, 95),
            "position_3d_error_max_m": max(position_errors),
            "vertical_abs_error_rms_m": rms(vertical_errors),
            "vertical_abs_error_95_m": percentile(vertical_errors, 95),
            "pseudorange_residual_rms_mean_m": mean(residual_rms),
            "pseudorange_residual_rms_95_m": percentile(residual_rms, 95),
        },
        "reference": {
            **reference,
            "position_3d_rms_delta_m": measured_rms - reference["position_3d_rms_m"],
            "epoch_count_matches": len(fixes) == REFERENCE_EPOCHS,
            "used_satellite_residual_count_matches": residual_count == REFERENCE_RESIDUALS,
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, help="GNSS_SDR_MARS_PVT_METRICS_CSV output")
    parser.add_argument("--mode", required=True, choices=sorted(REFERENCE))
    parser.add_argument("--start-tow", type=float, default=88441.0)
    parser.add_argument("--window-seconds", type=float, default=180.0)
    parser.add_argument("--output", help="write JSON here instead of stdout")
    args = parser.parse_args()

    result = score(args.csv, args.mode, args.start_tow, args.window_seconds)
    rendered = json.dumps(result, indent=2) + "\n"
    if args.output:
        Path(args.output).write_text(rendered, encoding="utf-8")
    else:
        print(rendered, end="")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, csv.Error) as error:
        raise SystemExit(f"score_mars_dynamic_baseline.py: {error}") from error
