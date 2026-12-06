#!/usr/bin/env bash
# Independent fixture: preserve the dual arena, change only the initial aircraft pose.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exp=$(dirname "$here")
root=$(realpath "$exp/../..")
review="$HOME/github_sync_20261130/RM27_drone_sim"
px="$HOME/px4_flip_recovery_20261120/harrier_closed_20261122"
bin="$px/build/px4_sitl_default/bin/px4"
expected=1a646ccf02875a2272e4ebaa053b9b7f2f7616c50a06480aaae3ac1b90325ba1
[[ $# == 1 && "$1" =~ ^[a-z0-9_]+$ ]] || { echo "Usage: $0 TRIAL"; exit 2; }
echo "$expected  $bin" | sha256sum --strict -c -
d="$here/evidence/$1"
mkdir -p "$here/evidence"
mkdir "$d"
exec 9<>"$exp/outbound_sitl/.lock"
flock -w 120 9 || { echo "Simulator still in use"; exit 75; }

# The world copy differs only by removal of the pre-spawned aircraft.
python3 "$review/tools/flip_recovery/harrier/arena_world.py" \
  "$exp/hangar_front_tag/rm27_hangar_front_tag.sdf" "$d/board_fixture.sdf"
source "$root/env.sh"
set +u
source "$px/build/px4_sitl_default/rootfs/gz_env.sh"
set -u
export GZ_SIM_RESOURCE_PATH="$root/rm27_sim/models:$root/rm27_sim/models/rmuc_2027/meshes:${GZ_SIM_RESOURCE_PATH:-}"
export PX4_HARRIER_SERVO=1
unset GZ_IP
params=$(cat "$review/tools/flip_recovery/harrier/profile.json")
for angle in 90 180; do
  python3 "$review/tools/flip_recovery/sweep/run_case.py" --repo "$px" \
    --out "$d/board_$angle" --instance "$((81+angle/90))" --airframe gz_x500_mono_cam \
    --world "$d/board_fixture.sdf" --model "$root/rm27_sim/models/drone_harrier/model.sdf" \
    --entity Drone-Harrier --tilt "$angle" --axis 90 --xy 23.70 8.06 --height .62 \
    --startup-timeout 120 --params "$params" 9>&- || { echo "Fixture runner failed at $angle degrees"; exit 1; }
done
python3 "$review/tools/flip_recovery/sweep/score.py" "$d/scored" "$d"
