#!/usr/bin/env bash
# An isolated Gazebo range check, with no PX4 or flight controller.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$here"
[[ $# -ge 1 && $# -le 2 && "$1" =~ ^tof_bench_[a-z0-9_]+$ && "${2:-ogre2}" =~ ^(ogre|ogre2)$ ]]
engine=${2:-ogre2}
out="$here/evidence/$1"
mkdir "$out"
source ../../../env.sh
set +u
source "$HOME/drone_sim/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh"
set -u
export PYTHONPATH="/opt/ros/lyrical/opt/gz_transport_vendor/lib/python:/opt/ros/lyrical/opt/gz_msgs_vendor/lib/python:${PYTHONPATH:-}"
python3 -B stage2/continuous_tof_observe.py bench "$out/bench.sdf" --engine "$engine"
sha256sum stage2/continuous_tof_observe.py "$out/bench.sdf" >"$out/bench.sha256"
export GZ_PARTITION="rm27_$1" GZ_IP=127.0.0.1
exec unshare --user --map-root-user --net -- bash -c '
    set -euo pipefail
    ip link set lo up
    ip link set lo multicast on
    ip route replace 224.0.0.0/4 dev lo
    out="$1" engine="$2"
    children=()
    finish() {
        for pid in "${children[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
        for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
    }
    trap finish EXIT
    for case in deck floor near; do
        setsid python3 -B stage2/continuous_tof_observe.py observe "$out/$case.csv" \
            --topic "/rm27/tof/down/scan/$case" >"$out/$case.log" 2>&1 &
        children+=("$!")
    done
    setsid gz sim --render-engine "$engine" -s -r "$out/bench.sdf" >"$out/gazebo.log" 2>&1 &
    children+=("$!")
    for attempt in {1..80}; do
        if [[ -f "$out/deck.csv" && -f "$out/floor.csv" && -f "$out/near.csv" &&
              $(wc -l <"$out/deck.csv") -gt 16 && $(wc -l <"$out/floor.csv") -gt 16 &&
              $(wc -l <"$out/near.csv") -gt 16 ]]; then
            exec_ok=1
            break
        fi
        sleep .25
    done
    [[ "${exec_ok:-0}" == 1 ]]
    python3 -B analysis/audit_tof_bench.py "$out" >"$out/bench_audit.json"
    cat "$out/bench_audit.json"
' _ "$out" "$engine"
