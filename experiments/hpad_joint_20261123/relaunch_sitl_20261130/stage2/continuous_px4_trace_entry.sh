#!/usr/bin/env bash
# Separate no-arm diagnostic logger profile. Never used to launch a flight.
set -euo pipefail
[[ "${RM27_IMU_DIAGNOSTIC:-0}" == 1 && -n "${RM27_PX4_IMU_TRACE:-}" ]]
build=$HOME/drone_sim/PX4-Autopilot/build/px4_sitl_default
work=$SIM_RUN/px4
mkdir -p "$work/etc/logging"
cp -a "$build/etc/." "$work/etc/"
for path in parameters.bson parameters_backup.bson gz_env.sh; do cp -L "$build/rootfs/$path" "$work/$path"; done
cat > "$work/etc/logging/logger_topics.txt" <<'TOPICS'
sensor_accel 0
sensor_gyro 0
vehicle_imu 0
sensor_combined 0
actuator_outputs 0
vehicle_attitude 0
vehicle_local_position 0
vehicle_visual_odometry 0
vehicle_status 0
vehicle_land_detected 0
vehicle_control_mode 0
estimator_status 0
estimator_status_flags 0
estimator_aid_src_ev_hgt 0
vehicle_command 0
vehicle_command_ack 0
timesync_status 0 0
timesync_status 0 1
TOPICS
export PX4_SIM_MODEL=gz_x500_mono_cam GZ_IP=127.0.0.1
cd "$work"
exec "$EXP_PX4_BIN" -d -w "$work"
