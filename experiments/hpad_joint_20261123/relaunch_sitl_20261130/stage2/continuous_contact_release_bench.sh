#!/usr/bin/env bash
# Measure only contact release under a vertical load, without PX4 or a flight controller.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$here"
[[ $# == 3 && "$1" =~ ^contact_release_[a-z0-9_]+$ && "$3" =~ ^[0-9]+$ ]] || exit 2
root=$(realpath ../../..)
input=$(realpath -e -- "$2")
out="$here/evidence/$1"
mkdir "$out"
source "$root/env.sh"
set +u
source "$root/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh"
set -u
export GZ_SIM_RESOURCE_PATH="$here/evidence/arena_texture_tuned_f04:$GZ_SIM_RESOURCE_PATH"
for shape in mesh primitive; do
    python3 -B analysis/make_contact_release_fixture.py "$input" "$3" "$shape" "$out/$shape.sdf"
done
sha256sum "$input" analysis/make_contact_release_fixture.py stage2/continuous_tof_observe.py \
    "$out"/{mesh,primitive}.sdf >"$out/inputs.sha256"

for shape in mesh primitive; do
    export GZ_IP=127.0.0.1 GZ_PARTITION="rm27_${1}_${shape}"
    unshare --user --map-root-user --net -- bash -c '
        set -euo pipefail
        out="$1" shape="$2" root="$3"
        ip link set lo up
        ip link set lo multicast on
        ip route replace 224.0.0.0/4 dev lo
        runs=()
        finish() {
            for pid in "${runs[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
            for pid in "${runs[@]}"; do wait "$pid" 2>/dev/null || true; done
        }
        trap finish EXIT
        setsid gz sim -s -r --render-engine ogre "$out/$shape.sdf" >"$out/$shape.gz.log" 2>&1 &
        runs+=("$!")
        setsid python3 -B "$root/scripts/truth_recorder.py" --out "$out/$shape.csv" \
            >"$out/$shape.truth.log" 2>&1 &
        runs+=("$!")
        for _ in {1..100}; do
            sim=$(tail -1 "$out/$shape.csv" 2>/dev/null | cut -d, -f3 || true)
            if [[ "$sim" =~ ^[0-9]+$ ]] && ((sim>=4000000)); then break; fi
            sleep .3
        done
        [[ "$sim" =~ ^[0-9]+$ ]] && ((sim>=4000000))
        printf "%s\n" "$sim" >"$out/$shape.load_sim_us.txt"
        timeout 4 gz topic -t /world/rm27_world/wrench/persistent -m gz.msgs.EntityWrench \
            -p '"'"'entity { name: "Drone-Harrier" type: MODEL } wrench { force { z: 31 } }'"'"'
        for _ in {1..80}; do
            last=$(tail -1 "$out/$shape.csv" | cut -d, -f3)
            if ((last-sim>=1500000)); then break; fi
            sleep .25
        done
        ((last-sim>=1500000))
    ' _ "$out" "$shape" "$root"
done

python3 -B - "$out" <<'PY'
import csv,json,statistics,sys
from pathlib import Path

d=Path(sys.argv[1])
results={}
for shape in ('mesh','primitive'):
    stamp=int((d/f'{shape}.load_sim_us.txt').read_text())
    with (d/f'{shape}.csv').open(newline='') as f:
        rows=[(int(r['sim_us']),float(r['z'])) for r in csv.DictReader(f)]
    z0=statistics.median(z for s,z in rows if stamp-500000<=s<=stamp)
    recent=[(s,z) for s,z in rows if stamp<s<=stamp+1500000]
    rises=[s for s,z in recent if z-z0>=.1]
    results[shape]=dict(baseline_m=z0,samples=len(recent),release_10cm=bool(rises),
                        time_to_10cm_s=(rises[0]-stamp)/1e6 if rises else None)
passed=(all(r['samples']>=25 for r in results.values())
        and not results['mesh']['release_10cm'] and results['primitive']['release_10cm'])
data=dict(reproduced_and_released=passed,results=results)
(d/'contact_release.json').write_text(json.dumps(data,indent=2)+'\n')
print(json.dumps(data,indent=2))
sys.exit(not passed)
PY
