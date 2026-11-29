#!/usr/bin/env bash
# The launcher owns one local PX4/Gazebo session. Its worker owns no other run.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exp=$(dirname "$here")
root=$(realpath "$exp/../..")
base="$exp/viewer_forward_20261127"
dual="$exp/dual_view_20261127"
workpkg="$root/wb_handoff_20261114/workpkg_20261115"

worker() {
  local trial=$1 d="$here/runs/$1"
  [[ -s "$d/outbound_profile.json" ]]
  cd "$exp"
  export EXP="$exp" RUN_ID="$trial" SIM_RUN="$d"
  source "$root/env.sh"
  set +u
  source "$HOME/harrier_apriltag_ws/install/local_setup.bash"
  set -u
  local settings
  settings=$(python3 "$here/config.py" env "$d/outbound_profile.json")
  eval "$settings"

  export PROFILE=vio_closed_loop RECORD=0 KEEP_RUNS=100 PX4_VIO_CONFIG=transport SIM_DDS_DEDUP=1
  export SIM_LATENCY_OBSERVATION=on
  export RUNENV="$workpkg/newpkg_fix18/runenv"
  export NP01_LAUNCHER="$RUNENV/run_stereo_inertial_sim_fix18.sh"
  export NP01_IDENTITY_RECORD="$workpkg/newpkg_fix19/recordenv/np01_identity_record.py"
  export WS="$HOME/px4_ws_201" ORB_ROOT="$HOME/ORB_SLAM3"
  export ORB_PROFILE="$ORB_ROOT/config/RM27_Harrier_IMU_Stereo_baseline.yaml"
  export EXP_ORB_BIN="$base/orb_exec.sh" ORB_NODE_BIN="$base/orb_exec.sh" WORKPKG_NODE_BIN="$base/orb_exec.sh"
  export EXP_WORLD_SDF="$exp/hangar_front_tag/rm27_hangar_front_tag.sdf"
  export EXP_PILOT="$here/pilot.py" SIM_NAVIGATION="$here/navigation.py" SIM_NAV_LABEL=checkerboard_outbound
  export EXP_TAG_LOCALIZER="$exp/kf_motion/tag_velocity.py"
  export EXP_PX4_BIN="$exp/height20/px4_ned/px4"
  export PX4_GZ_WORLD=rm27_world NP01_WORLD=rm27_world PX4_GZ_MODEL_NAME=Drone-Harrier TRUTH_ENTITY=Drone-Harrier
  export GZ_PARTITION="rm27_joint_20261123_$trial" ROS_DOMAIN_ID=0 EXP_XRCE_PORT=8984
  export EXP_TAG_BOOTSTRAP=1 EXP_TAG_FIRST=1 EXP_LIFT_TAG_CUE="$d/tag_lift.cue"
  export EXP_NATIVE_STEREO=1 EXP_NATIVE_IMU=1 EXP_PROBE_NO_STEREO=1 EXP_TAG_OBSERVE=0 EXP_CAPTURE_RC=0
  export PX4_GZ_SIM_RENDER_ENGINE=ogre PYTHONPATH="$root/scripts:${PYTHONPATH:-}"
  export EXP_TIMING20=1 EXP_HGT_DIAG=1 EXP_HGT_NED_FIX=1 EXP_TAG_MEAN_GAIN=0 NP01_VIEWER=1 EXP_GUI_FIRST=0
  export HAR_KF_LIB="$base/libORB_SLAM3.so" DUAL_SWAP_PROBE="$dual/swap_paced.so"
  export HAR_KF_TRACE="$d/kf_motion.csv" HAR_LOCAL_MAP_TRACE="$d/local_map_trace.csv"
  export QT_QPA_PLATFORM=xcb PANGOLIN_WINDOW_URI=x11://
  export HAR_DISPLAY_CPU=30 HAR_TIMING_NODE=1 HAR_LIFT_PWM=1850 HAR_EARLY_VERTICAL=0 HAR_VIO_CORES=0-7
  export PAD_PROFILE=roll_vertical PAD_PAIR_PWM=265 HAR_KF_RECORD=0
  export SUP_GEOMETRY_JSON="$exp/hpad_geometry.json"
  export NP01_SUPERVISOR=1 NP01_TRUTH_WATCHDOG=0
  export SUP_WARN_CLEARANCE=2.0 SUP_STOP_CLEARANCE=1.2 SUP_ENVELOPE=0.385971
  export SUP_MAX_XY_INIT=6.5 SUP_INIT_SECONDS=55 SUP_ACK_TIMEOUT=2.0
  export EXCITE_CONTROLLER=bounded EXCITE_WAIT_CAP_S=25.0 EXCITE_MAX_XY=8.0 EXCITE_WAVEFORM=square
  export EXCITE_FEEDBACK_STALE_S=0.6 NP01_VIO_START=immediate INIT_GATE=airborne INIT_GATE_AIRBORNE_HOLD=0.50
  export INIT_GATE_HEALTH_WINDOW=1.00 INIT_GATE_MIN_IMG_HZ=15.0
  unset SIM_DIAG_EXIT_AFTER PILOT_LINK_PROBE WSL_RELAX_FRESHNESS EXP_PX4_VIO_CFG
  export NP01_GATE_SNAPSHOT="$d/gate_snapshot.csv" ORB_INIT_METRICS="$d/orb_init_metrics.csv"
  cp "$SUP_GEOMETRY_JSON" "$d/geometry_at_run.json"
  cp "$ORB_PROFILE" "$d/orb_settings_at_run.yaml"
  printf '%s\n' "$GZ_PARTITION" > "$d/partition"
  printf 'automatic=1\nhuman_input=0\nreceiver=local virtual sticks during PX4 ALTCTL bootstrap\n' > "$d/automatic.txt"
  printf 'EXP_XRCE_PORT=%s\nROS_DOMAIN_ID=%s\nEXP_PILOT=%s\n' "$EXP_XRCE_PORT" "$ROS_DOMAIN_ID" "$EXP_PILOT" > "$d/isolation.txt"
  printf 'diag\n' > "$d/kf_policy.txt"
  sha256sum "$HAR_KF_LIB" "$EXP_PILOT" "$EXP_TAG_LOCALIZER" > "$d/kf_inputs.sha256"
  exec bash "$exp/runner.sh"
}

if [[ "${1:-}" == "--worker" ]]; then
  worker "${2:?run ID}"
fi

if [[ "${1:-}" == "--check" ]]; then
  exec python3 "$here/config.py" check "${2:-$here/profile.json}"
fi
if [[ $# -lt 1 || $# -gt 2 ]]; then
  printf 'Usage: bash %s RUN_ID [PROFILE.json]\n' "$0" >&2
  exit 2
fi

run=$1
d="$here/runs/$run"
# Keep the shared simulator ports and publish-boundary log exclusive.
exec 9>"$here/.lock"
flock -n 9 || { echo 'A single-leg run is already active.' >&2; exit 75; }
sockets=$(ss -H -uanp)
if grep -E ':(14550|8984)([[:space:]]|$)' <<< "$sockets"; then
  echo 'Simulator UDP ports are occupied; nothing was stopped.' >&2
  exit 75
fi
taskset -c 0-7,8-27,30 true
python3 -c 'import pyulog, numpy'
python3 "$here/config.py" prepare "${2:-$here/profile.json}" --run "$run"
settings=$(python3 "$here/config.py" env "$d/outbound_profile.json")
eval "$settings"
cd "$exp"
sha256sum -c "$base/sha256sums.txt"
sha256sum -c "$exp/viewer_fresh_20261126/inputs.sha256"
sha256sum -c "$exp/acceptance_20261126/criteria.sha256"

taskset -c 8-27 setsid bash "$here/launch.sh" --worker "$run" 9>&- > "$d/console.log" 2>&1 &
flight=$!
gui=
cleanup() {
  if [[ -n "$gui" ]]; then
    kill -TERM -- "-$gui" 2>/dev/null || true
    for _ in 1 2 3 4 5; do
      kill -0 -- "-$gui" 2>/dev/null || break
      sleep .2
    done
    # Gazebo can leave its client alive after the wrapper exits; the group
    # was created solely for this run by watch_gui.sh via setsid.
    kill -KILL -- "-$gui" 2>/dev/null || true
    wait "$gui" 2>/dev/null || true
  fi
  # Signal the runner only; its own trap cleans the processes it registered.
  if kill -0 "$flight" 2>/dev/null; then
    kill -TERM "$flight" 2>/dev/null || true
    wait "$flight" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

for _ in $(seq 1 45); do
  kill -0 "$flight" 2>/dev/null || break
  if [[ -s "$d/partition" ]] && grep -q 'gz_bridge 就绪' "$d/console.log"; then
    if [[ "$HEADLESS_GZ" == 0 ]]; then
      bash "$base/watch_gui.sh" "$d" 9>&- > "$d/watch_gui.log" 2>&1 &
      gui=$!
      printf '%s\n' "$gui" > "$d/watch_gui.pid"
      sleep 3
      python3 "$dual/restore_size.py" "$d/watch_gui.pid" --cap --width 1280 --height 720 > "$d/window_size_check.log" 2>&1 || true
    else
      printf 'observer disabled by profile\n' > "$d/watch_gui.log"
    fi
    break
  fi
  sleep 1
done

runner_status=0
wait "$flight" || runner_status=$?
cleanup
gui=
printf '%s\n' "$runner_status" > "$d/legacy_runner_exit.txt"
python3 "$here/audit.py" "$d"
