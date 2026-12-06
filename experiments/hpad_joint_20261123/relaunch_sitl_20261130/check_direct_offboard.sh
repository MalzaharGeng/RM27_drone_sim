#!/usr/bin/env bash
# Own a simulator-only loopback session. This probe does not publish ARM or RC.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exp=$(dirname "$here")
root=$(realpath "$exp/../..")
[[ $# == 1 && "$1" =~ ^[a-z0-9_]+$ ]] || exit 2
d="$here/evidence/$1"
mkdir "$d"
exec 9<>"$exp/outbound_sitl/.lock"
flock -n 9 || { echo "Wait for the ongoing simulator trial"; exit 75; }
if ss -H -uanp | grep -E ':(14550|9143)([[:space:]]|$)'; then
    echo "Simulator port already in use"; exit 75
fi
source "$root/env.sh"
set +u
source "$HOME/px4_ws_201/install/setup.bash"
set -u
export EXP="$exp" SIM_RUN="$d"
export EXP_WORLD_SDF="$exp/hangar_front_tag/rm27_hangar_front_tag.sdf"
export EXP_PX4_BIN="$exp/height20/px4_ned/px4"
export ROS_DOMAIN_ID=62 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="rm27_disarmed_probe_$1" PX4_UXRCE_DDS_PORT=9143
export PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_COM_OBL_RC_ACT=4 PX4_PARAM_SDLOG_MODE=2
export PX4_GZ_SIM_RENDER_ENGINE=ogre HEADLESS=1
agent=
sim=
finish() {
    if [[ -n "$sim" ]]; then
        kill -TERM -- "-$sim" 2>/dev/null || true
        wait "$sim" 2>/dev/null || true
    fi
    if [[ -n "$agent" ]]; then
        kill -TERM -- "-$agent" 2>/dev/null || true
        wait "$agent" 2>/dev/null || true
    fi
}
trap finish EXIT
trap 'exit 130' INT TERM HUP
setsid "$HOME/Micro-XRCE-DDS-Agent/build3/MicroXRCEAgent" udp4 -p 9143 9>&- >"$d/agent.log" 2>&1 &
agent=$!
setsid bash "$exp/start_px4.sh" 9>&- >"$d/px4.log" 2>&1 &
sim=$!
for _ in $(seq 1 36); do
    grep -q 'successfully created.*vehicle_attitude' "$d/px4.log" && break
    kill -0 "$sim" || exit 1
    sleep 1
done
python3 -B "$here/direct_offboard_probe.py" "$d/result.json"
