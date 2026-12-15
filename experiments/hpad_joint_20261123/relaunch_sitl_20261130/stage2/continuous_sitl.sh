#!/usr/bin/env bash
# Fixed launch pipeline for the opt-in continuous and precision-landing SITL profiles.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
exp=$(dirname "$here")
root=$(realpath "$exp/../..")
[[ $# == 2 && "$1" =~ ^direct_f04_continuous_[a-z0-9_]+$ && "$2" =~ ^(stage1|stage1_check)$ ]] || exit 2
[[ "${RM27_CONTINUOUS_PROFILE:-}" =~ ^(full|single_tag|nested_tag|full_nested_tag)$ ]] || exit 2
operation=$2
if [[ "${RM27_ALL_ROUTES:-0}" == 1 ]]; then
    [[ "$RM27_CONTINUOUS_PROFILE" == full_nested_tag && "${RM27_VIBA2_EXCITATION:-0}" == 1 &&
       "${RM27_TOF_AID:-0}" == 1 ]]
elif [[ "${RM27_ALL_ROUTES:-0}" != 0 ]]; then
    exit 2
fi
body_collision_mesh="$root/rm27_sim/models/gabel_airframe/meshes/gabel_collision.stl"
[[ "${RM27_TOF_AID:-0}" =~ ^[01]$ ]] || exit 2
if [[ "${RM27_TOF_AID:-0}" == 1 ]]; then
    [[ "$RM27_CONTINUOUS_PROFILE" == full_nested_tag &&
       "${RM27_TOF_OBSERVE:-0}" == 0 && "${RM27_IMU_DIAGNOSTIC:-0}" == 0 ]] || exit 2
fi
[[ "${RM27_TOF_OBSERVE:-0}" =~ ^[01]$ ]] || exit 2
if [[ "${RM27_TOF_OBSERVE:-0}" == 1 ]]; then
    [[ "$operation" == stage1_check && "${RM27_IMU_DIAGNOSTIC:-0}" == 0 ]] || exit 2
fi
export RM27_CONTINUOUS_BASE="$here"
orb_ba_build="$here/build/orb_local_ba_b01"
[[ "${RM27_VIBA2_EXCITATION:-0}" =~ ^[01]$ && "${RM27_VIBA2_RECORD:-0}" =~ ^[01]$ ]] || exit 2
if [[ "${RM27_VIBA2_RECORD:-0}" == 1 ]]; then
    [[ "${RM27_VIBA2_EXCITATION:-0}" == 1 ]] || exit 2
fi
unset RM27_DIRECT_RECORD_DIR

[[ "${RM27_ORB_FRAME_BIAS:-0}" =~ ^[01]$ ]] || exit 2
unset RM27_ORB_FRAME_BIAS_TRACE
orb_frame_bias_trace=
if [[ "${RM27_ORB_FRAME_BIAS:-0}" == 1 ]]; then
    [[ "${RM27_TOF_AID:-0}" == 1 ]] || exit 2
    orb_ba_build="$here/build/orb_frame_bias_b03"
    [[ "$(cat "$orb_ba_build/frame_bias_mode.txt")" == frame ]]
fi
if [[ "${RM27_VIBA2_EXCITATION:-0}" == 1 ]]; then
    [[ "${RM27_ORB_FRAME_BIAS:-0}" == 1 && "${RM27_TOF_AID:-0}" == 1 ]] || exit 2
    orb_ba_build="$here/build/orb_viba2_excitation_b04"
    [[ "$(cat "$orb_ba_build/frame_bias_mode.txt")" == frame ]]
fi
if [[ "${RM27_TOF_AID:-0}" == 1 ]]; then
    sha256sum --status -c "$orb_ba_build/orb_inputs.sha256"
fi
if [[ "$operation" =~ ^stage1(_check)?$ ]]; then
    [[ "${RM27_F04_STAGE1:-0}" == 1 && $(ip -o link show | cut -d: -f2 | xargs) == lo ]]
    [[ "${RM27_VIEWER:-0}" == 1 && "${RM27_EXCITATION:-}" == right_low && -z "${RM27_OUTBOUND_PLAN:-}" ]]
    if [[ "$RM27_CONTINUOUS_PROFILE" =~ ^(full|full_nested_tag)$ ]]; then
        [[ "${RM27_VIO_BUILD:-}" == a07 && "${RM27_VIO_CONTINUITY_GUARD:-0}" == 1 ]]
        sha256sum --status -c "$here/build/direct_vio_a07/inputs.sha256"
    else
        [[ "${RM27_VIO_BUILD:-}" == a06 && "${RM27_VIO_CONTINUITY_GUARD:-0}" == 0 ]]
    fi
    [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" && "${FASTDDS_BUILTIN_TRANSPORTS:-}" == UDPv4 ]]
fi
d="$here/evidence/$1"
exec 9<>"$exp/outbound_sitl/.lock"
flock -n 9 || { echo "A simulator session is already active" >&2; exit 75; }
if ss -H -uanp | grep -E ':(14550|9144|18570|14580|14280|13030)([[:space:]]|$)'; then
    echo "Simulator port already in use" >&2
    exit 75
fi
mkdir "$d"
if [[ "${RM27_VIBA2_EXCITATION:-0}" == 1 ]]; then
    python3 -B - "$here/stage2/continuous_viba2_geometry.json" <<'PYCERT'
import hashlib,json,pathlib,sys
p=pathlib.Path(sys.argv[1])
r=json.loads(p.read_text())
if not r["assets_sha256"] or any(r["intersections"].values()):
    raise SystemExit("H-pad yaw sweep clearance failed")
for name, sha in r["assets_sha256"].items():
    with open(name,"rb") as f:
        if hashlib.file_digest(f,"sha256").hexdigest()!=sha:
            raise SystemExit("H-pad yaw clearance input changed: "+name)
PYCERT
    sha256sum "$here/stage2/continuous.py" "$here/stage2/continuous_bootstrap_yaw.py" \
        "$here/stage2/continuous_viba2_geometry.json" "$here/direct_vio_entry.sh" \
        "$here/stage2/continuous_sitl.sh" "$here/stage2/continuous_tag.py" \
        "$here/stage2/continuous_nested_tag.py" "$here/stage2/continuous_down_pose.py" \
        > "$d/viba2_excitation_control.sha256"
    if [[ "${RM27_ALL_ROUTES:-0}" == 1 ]]; then
        sha256sum "$here/stage2/continuous_all_routes.py" "$here/stage2/continuous_route40_speed.py" \
            "$here/stage2/continuous_all_routes_survey.py" "$here/stage2/continuous_all_routes_geometry.json" \
            >> "$d/viba2_excitation_control.sha256"
        cp "$here/stage2/continuous_all_routes_geometry.json" "$d/"
    fi
    printf '%s\n' "${RM27_VIBA2_RECORD:-0}" >"$d/viba2_record_mode.txt"
fi
source "$root/env.sh"
if [[ "${2:-observe}" =~ ^(bootstrap|gcs|attitude_check|candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    texture="$here/evidence/arena_texture_tuned_f04"
    [[ -s "$texture/rmuc_2027/model.sdf" && -s "$texture/texture_manifest.json" ]]
    export GZ_SIM_RESOURCE_PATH="$texture:$GZ_SIM_RESOURCE_PATH"
    printf '%s\n' "$GZ_SIM_RESOURCE_PATH" > "$d/gz_resource_path.txt"
    (cd "$texture" && sha256sum rmuc_2027/model.sdf rmuc_2027/meshes/*.png texture_manifest.json) > "$d/f04.sha256"
fi
set +u
source "$HOME/px4_ws_201/install/setup.bash"
if [[ "${2:-observe}" =~ ^(bootstrap|gcs|attitude_check|candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    source "$HOME/harrier_apriltag_ws/install/local_setup.bash"
    python3 -c 'import apriltag'
fi
set -u
export EXP="$exp" SIM_RUN="$d"
if [[ "$operation" =~ ^stage1(_check)?$ ]]; then
    python3 -B "$here/f04_cruise3.py" "$d"
    sha256sum --status -c "$here/build/direct_vio_a06/inputs.sha256"
    sha256sum --status -c "$here/stage1_scene.sha256"
    cmp "$here/build/direct_vio_a06/inputs.sha256" "$here/evidence/${RM27_DRY_PROOF:?}/vio_build.sha256"
    cmp "$d/f04.sha256" "$here/evidence/${RM27_DRY_PROOF}/f04.sha256"
    cp "$here/stage1_scene.sha256" "$d/"
    cmp "$d/gz_resource_path.txt" "$here/evidence/direct_f04_outbound_20261202_opt01/gz_resource_path.txt"
    ip -o addr show > "$d/network_interfaces.txt"
    sha256sum "$here"/sitl_f04_flight.py "$here"/f04_{cruise3,fusion_edge,board_anchor,board_feedback}.py \
        "$here"/check_direct_preflight.sh "$here"/run_f04_stage1.sh "$here"/stage1_prelaunch.py >"$d/stage1_control.sha256"
    python3 -B "$here/stage1_prelaunch.py" "$d" "$operation"
    # Keep the frozen a06 stage-one baseline checks above. The Flight
    # adapter also needs an independent dry proof for the selected build.
    if [[ "$operation" == stage1 && "${RM27_VIO_CONTINUITY_GUARD:-0}" == 1 ]]; then
        [[ "$RM27_GUARDED_DRY_PROOF" =~ ^direct_f04_continuous_dry_[a-z0-9_]+$ ]]
        guarded_proof="$here/evidence/$RM27_GUARDED_DRY_PROOF"
        cmp "$here/build/direct_vio_a07/inputs.sha256" "$guarded_proof/vio_build.sha256"
        cmp "$d/stage1_control.sha256" "$guarded_proof/stage1_control.sha256"
        cmp "$d/f04.sha256" "$guarded_proof/f04.sha256"
        test -f "$guarded_proof/vio_continuity.jsonl"
        python3 -B - "$guarded_proof/flight_audit.json" <<'PYPROOF'
import json
import sys
with open(sys.argv[1]) as f:
    proof = json.load(f)
if (proof["verdict"] != "PASS" or
        not all(proof["checks"].get(k) is True for k in
                ("exactly_one_start", "disarmed", "all_motors_zero", "mode_acquired_then_released"))):
    raise SystemExit("a07 requires its matching independent disarmed flight audit")
PYPROOF
        if [[ "${RM27_TOF_AID:-0}" == 1 ]]; then
            tof_proof_input="$here/stage2/continuous_tof_observe.py"
            cmp "$orb_ba_build/orb_inputs.sha256" "$guarded_proof/vio_orb_local_ba_build.sha256"
            if [[ "${RM27_VIBA2_EXCITATION:-0}" == 1 ]]; then
                cmp "$d/viba2_excitation_control.sha256" "$guarded_proof/viba2_excitation_control.sha256"
                cmp "$d/viba2_record_mode.txt" "$guarded_proof/viba2_record_mode.txt"
            fi
            [[ $(cat "$guarded_proof/tof_sim_engine.txt") == ogre &&
               $(cat "$guarded_proof/tof_height_aid.txt") == 1 ]]
            sha256sum "$tof_proof_input" "$body_collision_mesh" | cmp - "$guarded_proof/tof_sim_source.sha256"
            python3 -B -c 'import json,sys; sys.exit(json.load(open(sys.argv[1]))["checks"].get("tof_preflight") is not True)' \
                "$guarded_proof/flight_audit.json"
        fi
        proof_inputs=("$guarded_proof/flight_audit.json" "$guarded_proof/vio_build.sha256")
        if [[ "${RM27_TOF_AID:-0}" == 1 ]]; then
            proof_inputs+=("$guarded_proof/vio_orb_local_ba_build.sha256")
        fi
        if [[ "${RM27_VIBA2_EXCITATION:-0}" == 1 ]]; then
            proof_inputs+=("$guarded_proof/viba2_excitation_control.sha256" "$guarded_proof/viba2_record_mode.txt")
        fi
        sha256sum "${proof_inputs[@]}" >"$d/continuous_guarded_dry_proof.sha256"
        export RM27_DRY_PROOF="$RM27_GUARDED_DRY_PROOF"
    fi
    export PX4_PARAM_EKF2_EV_DELAY=0
fi
git -C "$root" rev-parse HEAD > "$d/git_head.txt"
printf '%q ' "RM27_ALL_ROUTES=${RM27_ALL_ROUTES:-0}" "RM27_TOF_AID=${RM27_TOF_AID:-0}" "RM27_TOF_OBSERVE=${RM27_TOF_OBSERVE:-0}" \
    "RM27_ORB_FRAME_BIAS=${RM27_ORB_FRAME_BIAS:-0}" "RM27_VIBA2_EXCITATION=${RM27_VIBA2_EXCITATION:-0}" \
    "RM27_VIBA2_RECORD=${RM27_VIBA2_RECORD:-0}" >"$d/launch_command.txt"
if [[ "$operation" == stage1 && "${RM27_VIO_CONTINUITY_GUARD:-0}" == 1 ]]; then
    printf '%q ' "RM27_GUARDED_DRY_PROOF=$RM27_GUARDED_DRY_PROOF" >>"$d/launch_command.txt"
fi
printf '%q ' bash "$here/stage2/continuous_launch.sh" "$@" "$RM27_CONTINUOUS_PROFILE" >>"$d/launch_command.txt"
printf '\n' >>"$d/launch_command.txt"
printf '%s\n' "$RM27_CONTINUOUS_PROFILE" > "$d/continuous_profile.txt"
printf '%s\n' "${RM27_TOF_AID:-0}" > "$d/tof_height_aid.txt"
sha256sum "$here/stage2/"continuous* "$here/stage2/run_continuous_once.sh" \
    "$here/stage2/acceptance.py" "$here/stage2/front_handoff_geometry.json" \
    "$exp/tag_bootstrap/pose_geometry.py" "$exp/start_px4.sh" "$root/env.sh" \
    "$HOME/drone_sim/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh" > "$d/continuous_inputs.sha256"
cp "$here/evidence/direct_f04_stage2_review_20261203/return_board_height_geometry.json" "$d/return_geometry.json"
cp "$here/stage2/front_handoff_geometry.json" "$d/front_handoff_geometry.json"
cp "$here/stage2/continuous_turn_geometry.json" "$d/continuous_turn_geometry.json"
world="$exp/hangar_front_tag/rm27_hangar_front_tag.sdf"
if [[ "$RM27_CONTINUOUS_PROFILE" =~ ^(nested_tag|full_nested_tag)$ ]]; then
    python3 -B "$here/stage2/continuous_nested_world.py" "$world" "$d"
    world="$d/nested_world.sdf"
    sha256sum "$d"/nested_world.sdf "$d"/nested_tag_*.obj > "$d/nested_scene.sha256"
fi
if [[ "${RM27_TOF_OBSERVE:-0}" == 1 || "${RM27_TOF_AID:-0}" == 1 ]]; then
    tof_model="$root/rm27_sim/models/drone_harrier/model.sdf"
    tof_engine=ogre2
    tof_inputs=("$here/stage2/continuous_tof_observe.py")
    contact_args=()
    if [[ "${RM27_TOF_AID:-0}" == 1 ]]; then
        tof_engine=ogre
        tof_inputs+=("$body_collision_mesh")
        contact_args+=(--body-collision-mesh "$body_collision_mesh")
    fi
    printf '%s\n' "$tof_engine" >"$d/tof_sim_engine.txt"
    sha256sum "${tof_inputs[@]}" >"$d/tof_sim_source.sha256"
    python3 -B "$here/stage2/continuous_tof_observe.py" world "$world" "$tof_model" "$d/tof_world.sdf" \
        --engine "$tof_engine" "${contact_args[@]}"
    sha256sum "$world" "$tof_model" "$d/tof_world.sdf" >"$d/tof_scene.sha256"
    world="$d/tof_world.sdf"
fi
sha256sum "$world" > "$d/experimental_world.sha256"
python3 -B "$here/stage2/continuous_source_bundle.py" "$root" "$d/continuous_source.tar"
sha256sum "$d/continuous_source.tar" > "$d/continuous_source.sha256"
# Gazebo loads our explicit world. PX4 connects through its supported
# standalone interface, so its installed init scripts stay unmodified.
unset EXP_WORLD_SDF
export PX4_GZ_STANDALONE=1
export EXP_PX4_BIN="$exp/height20/px4_ned/px4"
if [[ "${RM27_IMU_DIAGNOSTIC:-0}" == 1 ]]; then
    [[ "$operation" == stage1_check ]] || exit 2
    [[ -z "${RM27_DIAGNOSTIC_IMU_DROP_AT_US:-}" || "$RM27_DIAGNOSTIC_IMU_DROP_AT_US" =~ ^[1-9][0-9]{7}$ ]] || exit 2
    printf '%s\n' "${RM27_DIAGNOSTIC_IMU_DROP_AT_US:-none}" >"$d/imu_diagnostic_injected_at_us.txt"
    trace_build="$here/build/px4_imu_trace_b04"
    if [[ "${RM27_IMU_DIAGNOSTIC_BASELINE:-0}" == 1 ]]; then
        trace_build="$here/build/px4_imu_trace_b05"
    fi
    sha256sum --status -c "$trace_build/inputs.sha256"
    export EXP_PX4_BIN="$trace_build/px4"
    export RM27_PX4_IMU_TRACE="$d/px4_imu_callback.csv"
    cp "$trace_build/inputs.sha256" "$d/imu_trace_build.sha256"
elif [[ "$RM27_CONTINUOUS_PROFILE" =~ ^(full|full_nested_tag)$ ]]; then
    gap_build="$here/build/px4_imu_guard_b01"
    sha256sum --status -c "$gap_build/inputs.sha256"
    export EXP_PX4_BIN="$gap_build/px4"
    cp "$gap_build/inputs.sha256" "$d/continuous_imu_gap_build.sha256"
fi
export ROS_DOMAIN_ID=63 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
if [[ "$operation" =~ ^stage1(_check)?$ ]]; then
    export ROS_STATIC_PEERS= PX4_GZ_WORLD=rm27_world PX4_GZ_MODEL_NAME=Drone-Harrier
fi
export GZ_PARTITION="rm27_mission_preflight_$1" PX4_UXRCE_DDS_PORT=9144
export PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_COM_OBL_RC_ACT=4 PX4_PARAM_SDLOG_MODE=2
export PX4_GZ_SIM_RENDER_ENGINE=ogre HEADLESS=1
if [[ "${RM27_TOF_OBSERVE:-0}" == 1 || "${RM27_TOF_AID:-0}" == 1 ]]; then
    export PX4_GZ_SIM_RENDER_ENGINE="$tof_engine"
fi
if [[ "${2:-observe}" =~ ^(candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    export PX4_PARAM_MPC_THR_HOVER=0.733 HAR_DISPLAY_CPU=30
fi
pids=()
finish() {
    local i
    for ((i=${#pids[@]}-1; i>=0; --i)); do
        kill -TERM -- "-${pids[i]}" 2>/dev/null || true
    done
    for _ in $(seq 1 30); do
        remaining=0
        for i in "${pids[@]}"; do
            if kill -0 -- "-$i" 2>/dev/null; then remaining=1; fi
        done
        [[ "$remaining" == 0 ]] && break
        sleep .2
    done
    for i in "${pids[@]}"; do
        if kill -0 -- "-$i" 2>/dev/null; then kill -KILL -- "-$i" 2>/dev/null || true; fi
        wait "$i" 2>/dev/null || true
    done
}
trap finish EXIT
trap 'exit 130' INT TERM HUP
if [[ "${2:-observe}" =~ ^(bootstrap|gcs|attitude_check|candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    setsid python3 -B "$here/texture_open_trace.py" "$texture/rmuc_2027" "$d" 9>&- >"$d/f04_open.log" 2>&1 &
    pids+=("$!")
    for _ in $(seq 1 40); do
        [[ -f "$d/f04_watch_ready" ]] && break
        sleep .05
    done
    [[ -f "$d/f04_watch_ready" ]]
fi
setsid "$HOME/Micro-XRCE-DDS-Agent/build3/MicroXRCEAgent" udp4 -p 9144 9>&- >"$d/agent.log" 2>&1 &
pids+=("$!")
if [[ "${2:-observe}"  =~ ^(gcs|attitude_check|candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    setsid python3 -B "$here/sitl_gcs_heartbeat.py" 9>&- >"$d/gcs.log" 2>&1 &
    pids+=("$!")
fi
if [[ "${RM27_TOF_OBSERVE:-0}" == 1 || "${RM27_TOF_AID:-0}" == 1 ]]; then
    export PYTHONPATH="/opt/ros/lyrical/opt/gz_transport_vendor/lib/python:/opt/ros/lyrical/opt/gz_msgs_vendor/lib/python:${PYTHONPATH:-}"
    setsid python3 -B "$here/stage2/continuous_tof_observe.py" observe "$d/tof_observations.csv" \
        9>&- >"$d/tof_observer.log" 2>&1 &
    pids+=("$!")
fi
(
    set +u
    source "$HOME/drone_sim/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh"
    exec setsid gz sim --render-engine "$PX4_GZ_SIM_RENDER_ENGINE" --verbose=1 -r -s "$world"
) 9>&- >"$d/gazebo.log" 2>&1 &
pids+=("$!")
if [[ "${RM27_IMU_DIAGNOSTIC:-0}" == 1 ]]; then
    export PYTHONPATH="/opt/ros/lyrical/opt/gz_transport_vendor/lib/python:/opt/ros/lyrical/opt/gz_msgs_vendor/lib/python:${PYTHONPATH:-}"
    setsid python3 -B "$here/stage2/continuous_record_imu.py" "$d/gazebo_imu.csv" 9>&- >"$d/imu_recorder.log" 2>&1 &
    pids+=("$!")
fi
px4_entry="$exp/start_px4.sh"
if [[ "${RM27_IMU_DIAGNOSTIC:-0}" == 1 ]]; then
    px4_entry="$here/stage2/continuous_px4_trace_entry.sh"
fi
setsid bash "$px4_entry" 9>&- >"$d/px4.log" 2>&1 &
pids+=("$!")
px4_pid=$!
for _ in $(seq 1 35); do
    grep -q 'successfully created.*vehicle_attitude' "$d/px4.log" && break
    kill -0 "$px4_pid" || exit 1
    sleep 1
done

# Only this disarmed diagnostic removes the "already airborne" input gate.
export WS="$HOME/px4_ws_201" ORB_ROOT="$HOME/ORB_SLAM3"
export PX4_VIO_CONFIG="$d/vio_preflight.yaml"
sed -E 's/^domain_id: 0([[:space:]]|$)/domain_id: 63\1/' \
    "$ORB_ROOT/config/px4_vio_sim_transport.yaml" > "$PX4_VIO_CONFIG"
grep -q '^domain_id: 63$' "$PX4_VIO_CONFIG"
export INIT_GATE='"off"'
export ORB_SETTINGS_FILE="$ORB_ROOT/config/RM27_Harrier_IMU_Stereo_baseline.yaml"
export ORB_NODE_BIN="$exp/viewer_forward_20261127/orb_exec.sh"
export HAR_KF_LIB="$exp/viewer_forward_20261127/libORB_SLAM3.so"
if [[ "${RM27_TOF_AID:-0}" == 1 ]]; then
    export HAR_KF_LIB="$orb_ba_build/libORB_SLAM3.so"
    cp "$orb_ba_build/orb_inputs.sha256" "$d/vio_orb_local_ba_build.sha256"
    export NP01_GATE_SNAPSHOT="$d/vio_gate_snapshot.csv"
    export HAR_LOCAL_MAP_TRACE="$d/vio_local_map.csv"
    if [[ "${RM27_ORB_FRAME_BIAS:-0}" == 1 ]]; then
        orb_frame_bias_trace="$d/vio_frame_bias_trace.csv"
        cp "$orb_ba_build/frame_bias_mode.txt" "$d/"
    fi
fi
export HAR_KF_TRACE="$d/kf_motion.csv" HAR_TIMING_NODE=1 HAR_KF_RECORD=0
export ORB_INIT_METRICS="$d/orb_init_metrics.csv"
stereo_bin="$WS/install/rm27_slam/lib/rm27_slam/stereo_slam_node"
if [[ "${2:-observe}" =~ ^(candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    candidate="$here/build/direct_vio_${RM27_VIO_BUILD:-a03}"
    sha256sum --status -c "$candidate/inputs.sha256"
    cp "$candidate/inputs.sha256" "$d/vio_build.sha256"
    export DIRECT_VIO_BIN="$candidate/stereo_inertial_sim_node"
    export RM27_DIRECT_ATTITUDE_VIO=1
    export ORB_NODE_BIN="$here/direct_vio_entry.sh"
    stereo_bin="$candidate/stereo_slam_node"
    export RM27_NATIVE_STEREO="$([[ -f "$candidate/native_stereo" ]] && echo 1 || echo 0)"
fi
sha256sum "$EXP_PX4_BIN" "$ORB_NODE_BIN" "$stereo_bin" "$ORB_SETTINGS_FILE" \
    "$HAR_KF_LIB" "$PX4_VIO_CONFIG" "$here"/*.py "$here"/*.sh "$here/f04_acceptance.json" >"$d/inputs.sha256"
export SIM_NAV_GUARD=false

# Keep Gazebo names intact; map only to ROS-safe names. Do not bridge truth.
python3 - "$d" "${2:-observe}" <<'PY'
import json
import os
from pathlib import Path
import subprocess
import sys
import time

out = Path(sys.argv[1])
sensors = {
    "left": ("/sensor/cam_left/image", "sensor_msgs/msg/Image", "gz.msgs.Image"),
    "right": ("/sensor/cam_right/image", "sensor_msgs/msg/Image", "gz.msgs.Image"),
    "imu": ("/sensor/imu_sensor/imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU"),
}
if sys.argv[2] in ("bootstrap", "gcs", "attitude_check", "candidate_check", "short", "outbound", "stage1_check", "stage1"):
    sensors["pressure"] = ("/sensor/air_pressure_sensor/air_pressure",
                           "sensor_msgs/msg/FluidPressure", "gz.msgs.FluidPressure")
for _ in range(25):
    names = subprocess.check_output(["gz", "topic", "-l"], text=True, timeout=6).splitlines()
    topics = {key: [n for n in names if "/model/Drone-Harrier/" in n and n.endswith(suffix)]
              for key, (suffix, _, _) in sensors.items()}
    if all(len(x) == 1 for x in topics.values()):
        break
    time.sleep(.45)
else:
    raise SystemExit(f"unavailable or ambiguous Gazebo sensors: {topics}")
ros = {key: items[0].replace("-", "_") for key, items in topics.items()}
(out / "bridge_topics.json").write_text(json.dumps(ros))
entries = [dict(gz_topic_name=topics[k][0], ros_topic_name=ros[k],
                ros_type_name=typ, gz_type_name=msg, direction="GZ_TO_ROS")
           for k, (_, typ, msg) in sensors.items()
           if os.getenv("RM27_NATIVE_STEREO")!="1" or k not in ("left","right")]
entries.append(dict(gz_topic_name="/clock", ros_topic_name="/clock",
                    ros_type_name="rosgraph_msgs/msg/Clock", gz_type_name="gz.msgs.Clock",
                    direction="GZ_TO_ROS"))
(out / "bridge.json").write_text(json.dumps(entries))
PY
setsid ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$d/bridge.json" \
    9>&- >"$d/bridge.log" 2>&1 &
pids+=("$!")
if [[ "${RM27_VIO_CONTINUITY_GUARD:-0}" == 1 ]]; then
    setsid python3 -B "$here/stage2/continuous_vio_guard.py" "$d" 9>&- >"$d/vio_guard.log" 2>&1 &
    pids+=("$!")
fi
if [[ "${2:-observe}" =~ ^(candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    (cd "$d" && export RM27_ORB_FRAME_BIAS_TRACE="$orb_frame_bias_trace"
        if [[ "${RM27_VIBA2_RECORD:-0}" == 1 ]]; then
            export RM27_DIRECT_RECORD_DIR="$d/orb_input_recording"
        fi
        exec setsid bash "$here/direct_vio_entry.sh" "$d/bridge_topics.json") \
        9>&- >"$d/vio.log" 2>&1 &
else
    (cd "$d" && exec setsid bash "$root/wb_handoff_20261114/workpkg_20261115/newpkg_fix18/runenv/run_stereo_inertial_sim_fix18.sh" \
        --no-viewer --no-bridge --topics-file "$d/bridge_topics.json") 9>&- >"$d/vio.log" 2>&1 &
fi
pids+=("$!")
if [[ "${2:-observe}" =~ ^(bootstrap|gcs|attitude_check|candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
    export PYTHONPATH="/opt/ros/lyrical/opt/gz_transport_vendor/lib/python:/opt/ros/lyrical/opt/gz_msgs_vendor/lib/python:${PYTHONPATH:-}"
    tag_entry="$exp/kf_motion/tag_velocity.py"
    if [[ "${2:-observe}" =~ ^(candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
        tag_entry="$here/stage2/continuous_tag.py"
    fi
    setsid python3 -B "$tag_entry" "$d" 9>&- >"$d/tag.log" 2>&1 &
    pids+=("$!")
    mapfile -t stereo_topics < <(python3 - "$d/bridge_topics.json" <<'PYTOPICS'
import json,sys
d=json.load(open(sys.argv[1]))
print(d["left"])
print(d["right"])
PYTOPICS
    )
    [[ "${#stereo_topics[@]}" == 2 ]]
    # This tracker publishes only camera pose/state. The inertial VIO keeps
    # its original acceleration gate and remains the only EV publisher.
    (cd "$d" && exec setsid "$stereo_bin" --ros-args \
        -r __node:=rm27_bootstrap_stereo \
        -r /slam/tracking_state:=/rm27/bootstrap/tracking_state \
        -p pose_topic:=/rm27/bootstrap/stereo_pose -p sync_tolerance:=0.005 \
        -p "left_topic:=${stereo_topics[0]}" -p "right_topic:=${stereo_topics[1]}" \
        -p "settings_file:=$ORB_SETTINGS_FILE") 9>&- >"$d/stereo.log" 2>&1 &
    pids+=("$!")
    if [[ "${2:-observe}" =~ ^(candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
        setsid python3 -B "$root/scripts/truth_recorder.py" --out "$d/truth.csv" --entity Drone-Harrier \
            9>&- >"$d/truth.log" 2>&1 &
        pids+=("$!")
    fi
    if [[ "$operation" =~ ^(attitude_check|candidate_check|short|outbound|stage1_check|stage1)$ ]]; then
        if [[ "$operation" =~ ^stage1(_check)?$ ]]; then
            timeout 7 gz model --list > "$d/scene_inventory.txt" || true
            ss -H -uanp > "$d/udp_sockets.txt"
            setsid python3 -B "$here/f04_board_anchor.py" "$d" 9>&- >"$d/board_camera.log" 2>&1 &
            pids+=("$!")
            for _ in $(seq 1 55); do
                [[ -s "$d/board_camera_ready" ]] && break
                sleep .10
            done
            [[ -s "$d/board_camera_ready" ]]
        fi
        cd "$d"
        if [[ "$operation" =~ ^(short|outbound|stage1)$ ]]; then
            if [[ "$operation" == stage1 ]]; then
                (cd "$d" && exec setsid python3 -B -u -X faulthandler "$here/stage2/continuous.py" "$d" "$operation") \
                    9>&- >"$d/controller.log" 2>&1 &
                controller=$!
                pids+=("$controller")
                set +e
                wait "$controller"
                result=$?
                set -e
                printf '%s\n' "$result" >"$d/controller_exit_status.txt"
                exit "$result"
            fi
            python3 -B "$here/sitl_f04_flight.py" "$d" "$operation"
        else
            python3 -B -X faulthandler "$here/sitl_f04_control.py" "$d"
            if [[ "${RM27_IMU_DIAGNOSTIC:-0}" == 1 ]]; then
                # Observe the disarmed system past the mode-release boundary.
                sleep 25
            fi
        fi
        exit
    fi
    args=()
    [[ "${2:-observe}" == gcs ]] && args+=(--require-preflight)
    cd "$d"
    python3 -B "$here/attitude_bootstrap_observe.py" "$d" "${args[@]}"
    exit
fi
args=()
[[ "${2:-observe}" == stop ]] && args+=(--stop)
python3 -B "$here/direct_preflight_sitl.py" "$d/result.json" "${args[@]}"
