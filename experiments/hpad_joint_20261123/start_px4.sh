#!/usr/bin/env bash
set -euo pipefail
build=$HOME/drone_sim/PX4-Autopilot/build/px4_sitl_default
work=$SIM_RUN/px4
px4_bin=${EXP_PX4_BIN:-$build/bin/px4}
mkdir -p "$work/etc/logging"
cp -a "$build/etc/." "$work/etc/"
for f in parameters.bson parameters_backup.bson gz_env.sh; do
  cp -L "$build/rootfs/$f" "$work/$f"
done
cat > "$work/etc/logging/logger_topics.txt" <<'TOPICS'
input_rc 0
rc_channels 0
manual_control_input 0 0
manual_control_setpoint 0
manual_control_switches 0
takeoff_status 0
actuator_outputs 0
actuator_motors 0
vehicle_attitude 20
vehicle_local_position 20
vehicle_status 0
vehicle_land_detected 0
vehicle_visual_odometry 0
estimator_aid_src_ev_pos 0
estimator_aid_src_ev_vel 0
estimator_aid_src_ev_hgt 0
estimator_aid_src_ev_yaw 0
estimator_status_flags 0
estimator_status 20
trajectory_setpoint 0
vehicle_odometry 20
vehicle_control_mode 0
position_controller_status 20
offboard_control_mode 0
vehicle_command 0
vehicle_command_ack 0
timesync_status 0 0
timesync_status 0 1
failsafe_flags 0
action_request 0
TOPICS
export PX4_SIM_MODEL=gz_x500_mono_cam GZ_IP=127.0.0.1
if [[ -n "${EXP_WORLD_SDF:-}" ]]; then
  world=$(realpath -e -- "$EXP_WORLD_SDF")
  [[ "$world" == "$EXP/hangar_front_tag/rm27_hangar_front_tag.sdf" ]]
  export EXP_WORLD_SDF="$world"
  sha256sum -- "$world" > "$SIM_RUN/experimental_world.sha256"
  # The copied configuration belongs exclusively to this SITL invocation.
  boot="$work/etc/init.d-posix/px4-rc.gzsim"
  [[ ! -L "$boot" ]]
  python3 - "$boot" <<'PYWORLD'
from pathlib import Path
import sys
path = Path(sys.argv[1])
text = path.read_text()
original = '${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf'
assert text.count(original) == 2
path.write_text(text.replace(original, '${EXP_WORLD_SDF}'))
PYWORLD
fi
cd "$work"
if [[ ${EXP_CAPTURE_RC:-0} == 1 ]]; then
  printf 'mono_us,source_ip,source_port,dest_port,msg_id,sys_id,comp_id,sequence,payload_hex\n' >"$SIM_RUN/rc_wire.csv"
  export EXP_RC_WIRE="$SIM_RUN/rc_wire.csv"
  exec env LD_PRELOAD="$EXP/rc_wire.so" "$px4_bin" -d -w "$work"
fi
exec "$px4_bin" -d -w "$work"
