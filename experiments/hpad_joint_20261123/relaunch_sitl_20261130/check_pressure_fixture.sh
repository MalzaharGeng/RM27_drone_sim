#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "$here"
[[ $# == 1 && "$1" =~ ^[a-z0-9_]+$ ]]
exec 9<>../outbound_sitl/.lock
flock -n 9 || exit 75
d="$here/evidence/$1"
mkdir "$d"
source ../../../env.sh
export GZ_PARTITION="rm27_pressure_fixture_$1" GZ_IP=127.0.0.1
export PYTHONPATH="/opt/ros/lyrical/opt/gz_transport_vendor/lib/python:/opt/ros/lyrical/opt/gz_msgs_vendor/lib/python:${PYTHONPATH:-}"
model=$(realpath ../../../rm27_sim/models/drone_harrier/model.sdf)
python3 -B pressure_fixture.py "$d" --model "$model"
sha256sum "$model" "$d/pressure.sdf" pressure_fixture.py pressure_height.py > "$d/inputs.sha256"
setsid gz sim -r -s "$d/pressure.sdf" 9>&- > "$d/gz.log" 2>&1 &
pid=$!
trap 'kill -TERM -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM HUP
python3 -B pressure_fixture.py "$d"
