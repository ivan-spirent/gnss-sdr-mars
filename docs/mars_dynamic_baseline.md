# Mars Molli 3D replay baseline

The paired profiles and runner establish a reproducible 180-second comparison
between external simulator satellite states and fitted broadcast GPS ephemerides.
Both cases use the same Molli I/Q file, assistance data, time origin, receiver
initial estimate, and 3D solver settings. Each invocation gets a UTC-stamped
directory under `build/mars_dynamic_baselines/` containing its resolved
configuration, receiver log, build options, I/Q checksum, raw per-satellite
metrics, and score JSON.

## Run

Configure a Mars build with unit tests enabled, then run either mode from the
repository root:

```sh
utils/scripts/run_mars_dynamic_baseline.sh external-states
utils/scripts/run_mars_dynamic_baseline.sh fitted-broadcast
```

An alternate CMake build directory can be supplied as the second argument. The
runner requires `ENABLE_MARS=ON` and `GNSS_PLANET_MARS=ON`, records the complete
CMake cache options and receiver binary checksum, and returns GNSS-SDR's exit
status. A nonzero status therefore marks a failed receiver startup or replay.
The JSON score is calculated from `GNSS_SDR_MARS_PVT_METRICS_CSV` and contains
the filtered counts and position/residual statistics for the requested window.
Each replay runs from its own run directory and gets an isolated runtime home
there. This keeps GNU Radio's FFTW wisdom, lock files, and receiver-relative
outputs with that attempt; input paths in the resolved config point back to the
repository. Existing GNU Radio and VOLK user preference files are copied into
the isolated home when present, and their status is recorded in the manifest.

## Shared replay inputs

| Item | Value |
| --- | --- |
| I/Q file | `Mars Molli 32 5 min/Mars_IQ_5_minutes_32_SV/2026_06_23_11_20_48_UTC_plus_00_00_capture_L1_30.00Msps_5_10_0.0dB_V1_A1_1.int8` |
| I/Q identity | Interleaved signed 8-bit I,Q; 30 Msps; runner records file size and full SHA-256 |
| Replay span | First 182 s, `SignalSource.samples=10920000000` raw bytes; score the first 180 s including the 180.0 s boundary epoch |
| Time origin | GPS week 2408, TOW 88441.000 s; sample offset zero |
| Assistance | `gps_mars_molli_32_5min_nav_ephemeris.xml`, `gps_iono.xml`, `gps_time_utc_model.xml`, and `gps_mars_molli_32_5min_navbits.csv` |
| Assisted timing | Enabled; `assisted_tow_start_ms=88441000`; 295 minimum NAV-bit matches; Costas branch repair enabled |
| Solver | RTKLIB `Single`, 3D; 500 ms output; PVT Kalman filter disabled; ionosphere/troposphere models off; RAIM/FDE on; initial LLH `(0°, 0°, 0 m)` |

The two profiles are [external states](../conf/File_input/GPS/gnss-sdr_GPS_L1_CA_Mars_Molli_32_5min_external_states_3d_baseline.conf)
and [fitted broadcast](../conf/File_input/GPS/gnss-sdr_GPS_L1_CA_Mars_Molli_32_5min_fitted_broadcast_3d_baseline.conf).
Their only navigation-source difference is explicit in the profile: external
states enable the simulator satellite/motion CSVs and disable fitted corrections;
fitted broadcast disables external states and enables the time-tagged correction
file `gps_mars_molli_32_5min_ephemeris_corrections_true_dynamic.csv`.
The scorer selects the inclusive 180-second window from integer receiver-TOW
milliseconds. Reported GPS TOW includes the approximately 2 ms receiver clock
bias, so using that field as the cutoff would wrongly drop the 180.0 s boundary
solution present in the archived reference.

## Regression references

The reviewed first-180-second run produced 326 valid fixes and 2,520 used-satellite
residuals in each mode. Position error is the 3D ECEF distance from Mars truth at
`(0°, 0°, 0 m)`, using the Mars equatorial and polar radii in GNSS-SDR.

| Orbit source | Position 3D RMS reference | Fixes | Used-satellite residuals |
| --- | ---: | ---: | ---: |
| External simulator states; fitted corrections off | 7.178 m | 326 | 2,520 |
| Fitted broadcast; time-tagged corrections on | 24.862 m | 326 | 2,520 |

These figures are historical references from the implementation review, not
measurements from the current checkout. Compare each runner's `score.json` with
the references and retain the run directory when build, input, or platform
differences explain a deviation. The score records exact count matches and the
position-RMS delta so future reruns can establish replay variability without
confusing it with a different I/Q file, assistance profile, or orbit source.
