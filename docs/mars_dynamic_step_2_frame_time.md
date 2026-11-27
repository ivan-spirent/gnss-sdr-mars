# Dynamic receiver step 2: frame and time investigation

## Findings

The Molli satellite export has a `GPS Time` metadata field of 1456446840 seconds. Interpreting it as GPS seconds gives week 2408, TOW 88440 seconds, matching the first `TOW_ms` value of 88440000 in the motion export. This establishes internal consistency between those two fields, but the CSV does not say whether each state row is tagged at signal reception or transmission.

The motion export has `Pos_X/Y/Z` and `Vel_X/Y/Z`, plus separate `Pos_X/Y/Z_ECI` and `Vel_X/Y/Z_ECI` columns. The satellite export has `Sat_Pos_X/Y/Z` and `Sat_Vel_X/Y/Z` without a frame suffix. The workspace SPICE frame files define `ECEF` as Earth-centered relative to ITRF93 and `ECI` as Earth-centered relative to J2000. Those definitions do not explicitly bind the CSV fields to those frames, and they do not define the Mars-center state in the export frame.

Run the independent consistency check with:

```sh
python3 utils/scripts/inspect_mars_external_truth_frames.py
```

For the checked Molli data, the Euclidean norm of `Sat_Pos - Pos` agrees with the exported `Range` for 2,813 matched satellite/receiver samples (RMS error 0.000056 m, maximum absolute error 0.000185 m). This supports using the position values in a common coordinate system and a metre scale when `Range` is in metres. It does not establish their absolute origin or orientation.

Velocity consistency is not established. Projecting `Sat_Vel - Vel` onto the same-epoch line of sight differs from `Range_rate` by 16.57 m/s RMS and up to 43.01 m/s. A one-second forward difference of the position-derived geometric range differs from `Range_rate` by 16.63 m/s RMS and up to 43.08 m/s. The velocity frame, epoch meaning, and range-rate convention need clarification before using these fields for a dynamic solution.

## Runtime behavior

The external-state path currently interpolates both files at receive epoch `sol->time`, after RTKLIB has computed transmission-time satellite states. It then replaces those states with `configured receiver position + (satellite position - receiver position)`. This retains a dependency on the configured initial receiver position and does not transform the satellite state into Mars-centered, Mars-fixed coordinates.

The external-state path now emits a one-time diagnostic when the Mars frame/origin mapping is undefined, when receiver motion samples are unavailable, and for each GPS PRN with no usable orbit sample. It continues to use the legacy relative-delta calculation so the step 1 diagnostic profile remains runnable; that path must not be treated as a completed Mars frame transform.

## Input required to finish the transform

The simulator export definition or scenario documentation needs to specify:

- The origin, axes, and units for satellite and receiver position fields.
- The frame and units for each velocity field, including whether velocity is inertial or a derivative in a rotating frame.
- The time scale and epoch for `GPS Time` and `TOW_ms`, and whether each row's satellite state is at receive time or transmit time.
- A Mars-center state and frame rotation that map those exported coordinates into the selected Mars body-fixed frame.

Until those conventions are available, a Mars-center subtraction, frame rotation, velocity rotation term, or transmission-time interpolation would require an unsupported assumption. Therefore the transformed-range/range-rate and initial-estimate independence acceptance checks remain open.
