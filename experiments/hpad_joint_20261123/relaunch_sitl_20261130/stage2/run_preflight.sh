#!/usr/bin/env bash
# Ground fixtures only: no Start, ARM, motor, or attitude/position setpoints.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cand=$(dirname "$here")
exp=$(dirname "$cand")
root=$(realpath "$exp/../..")
if [[ $# == 2 && "$1" =~ ^direct_f04_stage2_dry_[a-z0-9_]+$ && "$2" =~ ^(0|90)$ ]]; then
    exec unshare --user --map-root-user --net -- bash -c '
        set -euo pipefail
        ip link set lo up
        ip link set lo multicast on
        ip route replace 224.0.0.0/4 dev lo
        exec bash "$1" "$2" "$3" private
    ' _ "$here/run_preflight.sh" "$@"
fi
[[ $# == 3 && "$3" == private && "$1" =~ ^direct_f04_stage2_dry_[a-z0-9_]+$ &&
   "$2" =~ ^(0|90)$ && $(ip -o link show | cut -d: -f2 | xargs) == lo &&
   -n "${DISPLAY:-}" ]]
exec 9<>"$exp/outbound_sitl/.lock"
flock -n 9 || { echo "Simulator is in use" >&2; exit 75; }
d="$cand/evidence/$1"
mkdir "$d"
pids=()
clean() {
    local i p
    for ((i=${#pids[@]}-1; i>=0; i--)); do
        kill -TERM -- "-${pids[i]}" 2>/dev/null || true
    done
    for _ in {1..20}; do
        local running=0
        for p in "${pids[@]}"; do
            if kill -0 -- "-$p" 2>/dev/null; then running=1; fi
        done
        (( running )) || break
        sleep .15
    done
    for p in "${pids[@]}"; do
        kill -KILL -- "-$p" 2>/dev/null || true
        wait "$p" 2>/dev/null || true
    done
}
trap clean EXIT
trap 'exit 130' INT TERM HUP
run() {
    local log=$1
    shift
    printf '%q ' "$@" >> "$d/launch_command.txt"
    printf '\n' >> "$d/launch_command.txt"
    setsid "$@" 9>&- >"$d/$log.log" 2>&1 &
    pids+=("$!")
}
source "$root/env.sh"
set +u
source "$HOME/px4_ws_201/install/setup.bash"
source "$HOME/harrier_apriltag_ws/install/local_setup.bash"
set -u
export PYTHONPATH="/opt/ros/lyrical/opt/gz_transport_vendor/lib/python:/opt/ros/lyrical/opt/gz_msgs_vendor/lib/python:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=63 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=
export GZ_PARTITION="rm27_stage2_$1" GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
unset PX4_GZ_STANDALONE
export PX4_GZ_WORLD=rm27_world PX4_GZ_MODEL_NAME=Drone-Harrier PX4_HARRIER_SERVO=1
export PX4_SIM_MODEL=gz_x500_mono_cam PX4_GZ_SIM_RENDER_ENGINE=ogre PX4_UXRCE_DDS_PORT=9144 HEADLESS=1
export PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_COM_OBL_RC_ACT=4 PX4_PARAM_SDLOG_MODE=2
export PX4_PARAM_EKF2_EV_DELAY=0 PX4_PARAM_EKF2_EV_CTRL=0 PX4_PARAM_MPC_THR_HOVER=0.733
# Flip module is loaded for idle telemetry. Do not enable recovery in this fixture.
export PX4_PARAM_FLIP_EN=0
export RM27_VIEWER=1 RM27_NATIVE_STEREO=1 HAR_DISPLAY_CPU=30 RM27_DIRECT_ATTITUDE_VIO=1
export ORB_ROOT="$HOME/ORB_SLAM3" ORB_SETTINGS_FILE="$HOME/ORB_SLAM3/config/RM27_Harrier_IMU_Stereo_baseline.yaml"
export HAR_KF_LIB="$exp/viewer_forward_20261127/libORB_SLAM3.so"
export ORB_INIT_METRICS="$d/orb_init_metrics.csv" HAR_KF_TRACE="$d/kf_motion.csv" HAR_TIMING_NODE=1 HAR_KF_RECORD=0
export PX4_VIO_CONFIG="$d/vio_preflight.yaml"
vio="$cand/build/direct_vio_a06"
export DIRECT_VIO_BIN="$vio/stereo_inertial_sim_node"
texture="$cand/evidence/arena_texture_tuned_f04"
export GZ_SIM_RESOURCE_PATH="$texture:$GZ_SIM_RESOURCE_PATH"
prior="$cand/evidence/direct_f04_stage1_20261202_07"
build="$cand/build/px4_flip_transport"
px="$build/build/px4_sitl_default"
baseline="$root/PX4-Autopilot/build/px4_sitl_default"
printf '%s\n' "$GZ_SIM_RESOURCE_PATH" >"$d/gz_resource_path.txt"
cmp "$d/gz_resource_path.txt" "$prior/gz_resource_path.txt"
ip -o addr show >"$d/network_interfaces.txt"
git -C "$root" rev-parse HEAD >"$d/git_head.txt"
(cd "$build" && sha256sum -c rm27_candidate.sha256) >"$d/px4_manifest_check.txt"
sha256sum -c "$vio/inputs.sha256" "$cand/stage1_scene.sha256" >"$d/vio_manifest_check.txt"
(cd "$texture" && sha256sum -c "$prior/f04.sha256") >"$d/texture_manifest_check.txt"
python3 -B "$here/prepare.py" "$d" "$2"
# Keep PX4 telemetry input active, but isolate the candidate's EV output from EKF.
sed -E 's/^domain_id: 0([[:space:]]|$)/domain_id: 63\1/' "$ORB_ROOT/config/px4_vio_sim_transport.yaml" >"$PX4_VIO_CONFIG"
grep -q '^domain_id: 63$' "$PX4_VIO_CONFIG"
work="$d/px4"
mkdir -p "$work/etc/logging"
cp -a "$px/etc/." "$work/etc/"
cp -L "$baseline/rootfs/"parameters{,_backup}.bson "$work/"
cp "$baseline/rootfs/gz_env.sh" "$work/"
airframe="$work/etc/init.d-posix/airframes/4010_gz_x500_mono_cam"
grep -qx 'param set EKF2_EV_CTRL 7' "$airframe"
sed -i 's/^param set EKF2_EV_CTRL 7$/param set EKF2_EV_CTRL 0/' "$airframe"
# Use the same Gazebo startup path as the verified f04 launch, with the
# isolated world copy. No entity-state services are invoked after startup.
export EXP_WORLD_SDF="$d/fixture.sdf"
python3 - "$work/etc/init.d-posix/px4-rc.gzsim" <<'PYWORLD'
from pathlib import Path
import sys
p = Path(sys.argv[1])
s = p.read_text()
assert s.count('${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf') == 2
p.write_text(s.replace('${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf','${EXP_WORLD_SDF}'))
PYWORLD
cp "$prior/bridge.json" "$prior/bridge_topics.json" "$d/"
cat >"$work/etc/logging/logger_topics.txt" <<'TOPICS'
vehicle_status 0
vehicle_attitude 20
vehicle_angular_velocity 20
vehicle_land_detected 0
vehicle_control_mode 0
vehicle_local_position 20
actuator_outputs 0
actuator_motors 0
flip_recovery_status 0
flip_recovery_control 0
vehicle_command 0
vehicle_command_ack 0
timesync_status 0 0
timesync_status 0 1
estimator_status_flags 0
sensor_combined 20
sensor_baro 20
input_rc 0
manual_control_input 0 0
manual_control_setpoint 0
offboard_control_mode 0
trajectory_setpoint 0
vehicle_visual_odometry 0
TOPICS
export -p | grep -E ' (ROS_|GZ_|PX4_|RM27_|ORB_|HAR_|FASTDDS_|DIRECT_VIO)' >"$d/runtime_env.txt"
sha256sum "$here/"{prepare.py,run_preflight.sh,observe.py} "$cand/"{sitl_gcs_heartbeat.py,direct_vio_entry.sh,relaunch_readiness.py} "$px/bin/px4" \
    "$DIRECT_VIO_BIN" "$HAR_KF_LIB" "$ORB_SETTINGS_FILE" "$PX4_VIO_CONFIG" "$work/"parameters{,_backup}.bson \
    "$work/etc/init.d-posix/rcS" "$work/etc/init.d-posix/airframes/4010_gz_x500_mono_cam" \
    "$work/etc/init.d-posix/px4-rc.gzsim" "$work/gz_env.sh" "$work/etc/logging/logger_topics.txt" > "$d/inputs.sha256"
run f04_open python3 -B "$cand/texture_open_trace.py" "$texture/rmuc_2027" "$d"
for _ in {1..30}; do [[ -f "$d/f04_watch_ready" ]] && break; sleep .05; done
[[ -f "$d/f04_watch_ready" ]]
run agent "$HOME/Micro-XRCE-DDS-Agent/build3/MicroXRCEAgent" udp4 -p 9144
run gcs python3 -B "$cand/sitl_gcs_heartbeat.py"
cd "$work"
run px4 "$px/bin/px4" -d -w "$work"
cd "$d"
for _ in {1..18}; do
    if timeout 8 gz topic -l >"$d/gz_topics.txt" 2>/dev/null &&
       grep -qx '/world/rm27_world/clock' "$d/gz_topics.txt" &&
       grep -q '/sensor/cam_left/image$' "$d/gz_topics.txt"; then
        break
    fi
    sleep .65
done
grep -qx '/world/rm27_world/clock' "$d/gz_topics.txt"
timeout 10 gz model --list >"$d/scene_inventory.txt" || true
timeout 8 gz topic -l >"$d/gz_topics.txt"
ss -H -uanp >"$d/udp_sockets.txt"
run truth python3 -B "$root/scripts/truth_recorder.py" --out "$d/truth.csv" --entity Drone-Harrier
run bridge ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$d/bridge.json"
run vio bash "$cand/direct_vio_entry.sh" "$d/bridge_topics.json"
overlay="$cand/build/stage2_flip_messages"
sha256sum -c "$overlay/inputs.sha256" >"$d/flip_message_manifest_check.txt"
sha256sum "$here/flip_observer.py" >>"$d/inputs.sha256"
run flip_observer bash -c 'source "$1" && exec python3 -B "$2" "$3"' _     "$overlay/install/local_setup.bash" "$here/flip_observer.py" "$d/flip_dds.jsonl"
run observer env "PYTHONPATH=$cand:$PYTHONPATH" python3 -B "$here/observe.py" "$d" "$2"
set +e
wait "${pids[-1]}"
result=$?
set -e
printf '%s\n' "$result" >"$d/observer_exit_status.txt"
exit "$result"
