#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: $0 {external-states|fitted-broadcast} [build-directory]" >&2
}

if [[ $# -lt 1 || $# -gt 2 ]]; then
    usage
    exit 2
fi

mode=$1
case "$mode" in
    external-states)
        profile="conf/File_input/GPS/gnss-sdr_GPS_L1_CA_Mars_Molli_32_5min_external_states_3d_baseline.conf"
        reference_rms_m=7.178
        orbit_label="external simulator satellite states; fitted broadcast corrections disabled"
        ;;
    fitted-broadcast)
        profile="conf/File_input/GPS/gnss-sdr_GPS_L1_CA_Mars_Molli_32_5min_fitted_broadcast_3d_baseline.conf"
        reference_rms_m=24.862
        orbit_label="fitted broadcast GPS ephemerides with time-tagged corrections; external states disabled"
        ;;
    *)
        usage
        exit 2
        ;;
esac

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
build_dir=${2:-build}
if [[ "$build_dir" != /* ]]; then
    build_dir="$repo_root/$build_dir"
fi
build_dir=$(cd "$build_dir" && pwd)
cd "$repo_root"

executable="$build_dir/src/main/gnss-sdr"
cache="$build_dir/CMakeCache.txt"
iq_file="Mars Molli 32 5 min/Mars_IQ_5_minutes_32_SV/2026_06_23_11_20_48_UTC_plus_00_00_capture_L1_30.00Msps_5_10_0.0dB_V1_A1_1.int8"
navbits_file="gps_mars_molli_32_5min_navbits.csv"
ephemeris_file="gps_mars_molli_32_5min_nav_ephemeris.xml"
corrections_file="gps_mars_molli_32_5min_ephemeris_corrections_true_dynamic.csv"
satellite_file="Mars Molli 32 5 min/5 minutes IQ 32 SV Molli_scenario_data/sat_data_V1A1.csv"
motion_file="Mars Molli 32 5 min/5 minutes IQ 32 SV Molli_scenario_data/motion_V1.csv"

for required_file in "$profile" "$iq_file" "$navbits_file" "$ephemeris_file" "$corrections_file" "$cache" "$executable"; do
    if [[ ! -f "$required_file" ]]; then
        echo "Required baseline input is missing: $required_file" >&2
        exit 1
    fi
done
if [[ ! -x "$executable" ]]; then
    echo "Receiver binary is not executable: $executable" >&2
    exit 1
fi
if [[ "$mode" == external-states ]]; then
    for required_file in "$satellite_file" "$motion_file"; do
        if [[ ! -f "$required_file" ]]; then
            echo "Required external-state input is missing: $required_file" >&2
            exit 1
        fi
    done
fi
if ! grep -q '^ENABLE_MARS:BOOL=ON$' "$cache" || ! grep -q '^GNSS_PLANET_MARS:BOOL=ON$' "$cache"; then
    echo "The selected build must have ENABLE_MARS=ON and GNSS_PLANET_MARS=ON." >&2
    exit 1
fi

run_id="molli_3d_${mode}_$(date -u +%Y%m%dT%H%M%S%NZ)"
run_dir="$repo_root/build/mars_dynamic_baselines/$run_id"
mkdir -p "$run_dir"
runtime_home="$run_dir/runtime-home"
mkdir -p "$runtime_home/.gnuradio" "$runtime_home/.volk_gnsssdr"
gnuradio_preferences="not-present"
volk_preferences="not-present"
if [[ -n "${HOME:-}" && -f "$HOME/.gnuradio/config.conf" ]]; then
    cp "$HOME/.gnuradio/config.conf" "$runtime_home/.gnuradio/config.conf"
    gnuradio_preferences="copied"
fi
if [[ -n "${HOME:-}" && -f "$HOME/.volk_gnsssdr/volk_gnsssdr_config" ]]; then
    cp "$HOME/.volk_gnsssdr/volk_gnsssdr_config" "$runtime_home/.volk_gnsssdr/volk_gnsssdr_config"
    volk_preferences="copied"
fi
run_config="$run_dir/config.conf"
sed -e "s/__RUN_ID__/$run_id/g" \
    -e "s|=\./|=$repo_root/|g" \
    "$repo_root/$profile" > "$run_config"
if grep -q '__RUN_ID__' "$run_config"; then
    echo "Could not expand output paths in $profile" >&2
    exit 1
fi

cmake -LA -N "$build_dir" > "$run_dir/build_options.txt"
iq_bytes=$(stat -c '%s' "$iq_file")
iq_sha256=$(sha256sum "$iq_file" | awk '{print $1}')
binary_sha256=$(sha256sum "$executable" | awk '{print $1}')
{
    printf 'run_id=%s\n' "$run_id"
    printf 'mode=%s\n' "$mode"
    printf 'created_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    printf 'git_commit=%s\n' "$(git rev-parse HEAD)"
    printf 'build_directory=%s\n' "$build_dir"
    printf 'receiver_working_directory=%s\n' "$run_dir"
    printf 'isolated_runtime_home=%s\n' "$runtime_home"
    printf 'gnuradio_user_preferences=%s\n' "$gnuradio_preferences"
    printf 'volk_user_preferences=%s\n' "$volk_preferences"
    printf 'build_options_file=%s\n' "$run_dir/build_options.txt"
    printf 'receiver_binary_sha256=%s\n' "$binary_sha256"
    printf 'iq_file=%s\n' "$iq_file"
    printf 'iq_bytes=%s\n' "$iq_bytes"
    printf 'iq_sha256=%s\n' "$iq_sha256"
    printf 'iq_format=interleaved signed 8-bit I,Q (ibyte), 30 Msps\n'
    printf 'replay_window=first 182 seconds of input; score GPS TOW 88441.0 through 88621.0 seconds inclusive\n'
    printf 'input_bytes=10,920,000,000; 2-second tail flushes the scored 180.0-second PVT epoch\n'
    printf 'score_window_basis=integer receiver TOW milliseconds; reported GPS TOW includes the receiver clock bias\n'
    printf 'gps_time_origin=week 2408, TOW 88441.000 s; sample offset 0\n'
    printf 'orbit_source=%s\n' "$orbit_label"
    printf 'assistance_ephemeris=%s\n' "$ephemeris_file"
    printf 'assistance_navbits=%s\n' "$navbits_file"
    printf 'assistance_start_tow_ms=88441000\n'
    printf 'assistance_costas_repair=true; assisted_tow=true; minimum_nav_match_bits=295\n'
    printf 'ephemeris_corrections=%s\n' "$corrections_file"
    printf 'reference_position_3d_rms_m=%s\n' "$reference_rms_m"
    printf 'profile=%s\n' "$profile"
    printf 'profile_settings:\n'
    grep -E '^(GNSS-SDR\.AGNSS_XML_enabled|GNSS-SDR\.AGNSS_gps_ephemeris_xml|GPS\.prns|SignalSource\.(filename|item_type|sampling_frequency|samples)|TelemetryDecoder_1C\.(enable_assisted_tow|assisted_nav_bits_file|assisted_nav_min_match_bits|assisted_tow_start_ms)|PVT\.(positioning_mode|enable_pvt_kf|enable_gps_ephemeris_corrections|gps_ephemeris_corrections_file|enable_external_sat_positions|external_sat_positions_file|external_receiver_motion_file))=' "$run_config" || true
} > "$run_dir/manifest.txt"

echo "Running $run_id; logs, configuration, metrics, and score will be saved under $run_dir"
cd "$run_dir"
set +e
env HOME="$runtime_home" \
    GNSS_SDR_MARS_PVT_METRICS_CSV="$run_dir/metrics.csv" \
    "$executable" "--config_file=$run_config" 2>&1 | tee "$run_dir/receiver.log"
replay_status=${PIPESTATUS[0]}
set -e
cd "$repo_root"
printf 'replay_exit_status=%s\n' "$replay_status" >> "$run_dir/manifest.txt"
if [[ $replay_status -ne 0 ]]; then
    exit "$replay_status"
fi

python3 "$repo_root/utils/scripts/score_mars_dynamic_baseline.py" \
    --csv "$run_dir/metrics.csv" \
    --mode "$mode" \
    --start-tow 88441 \
    --window-seconds 180 \
    --output "$run_dir/score.json"
printf 'score_file=%s\n' "$run_dir/score.json" >> "$run_dir/manifest.txt"
