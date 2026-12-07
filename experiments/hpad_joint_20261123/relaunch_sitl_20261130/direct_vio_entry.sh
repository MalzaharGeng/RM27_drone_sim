#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
[[ "$DIRECT_VIO_BIN" == "$here"/build/direct_vio_*/stereo_inertial_sim_node ]]
[[ "$ROS_DOMAIN_ID" == 63 && "$ROS_AUTOMATIC_DISCOVERY_RANGE" == LOCALHOST ]]
mapfile -t topics < <(python3 - "$1" <<'PY'
import json, sys
with open(sys.argv[1]) as f:
    topics=json.load(f)
for name in ("left","right","imu"):
    print(topics[name])
PY
)
[[ "${#topics[@]}" == 3 ]]
viewer=false
if [[ "${RM27_VIEWER:-0}" == 1 ]]; then
    [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]
    viewer=true
fi
echo "Candidate VIO, ORB Viewer=$viewer, DDS local domain $ROS_DOMAIN_ID"
export LD_PRELOAD="$HAR_KF_LIB"
export HAR_NATIVE_RX="${HAR_KF_TRACE%/*}/native_stereo_rx.csv"
record_args=()
if [[ -n "${RM27_DIRECT_RECORD_DIR:-}" ]]; then
    [[ "${RM27_VIBA2_EXCITATION:-0}" == 1 && "${RM27_VIBA2_RECORD:-0}" == 1 &&
       "$RM27_DIRECT_RECORD_DIR" == "$PWD/orb_input_recording" && ! -e "$RM27_DIRECT_RECORD_DIR" ]]
    record_args=(-p "record_dir:=$RM27_DIRECT_RECORD_DIR")
fi
exec "$DIRECT_VIO_BIN" --ros-args "${record_args[@]}" \
    -p "left_topic:=${topics[0]}" -p "right_topic:=${topics[1]}" -p "imu_topic:=${topics[2]}" \
    -p clock_topic:=/clock -p "vocab_file:=$ORB_ROOT/Vocabulary/ORBvoc.txt" \
    -p "settings_file:=$ORB_SETTINGS_FILE" -p "px4_config:=$PX4_VIO_CONFIG" \
    -p "use_viewer:=$viewer" -p sync_tolerance:=0.005 -p 'init_gate:="off"' -p sim_nav_guard:=false
