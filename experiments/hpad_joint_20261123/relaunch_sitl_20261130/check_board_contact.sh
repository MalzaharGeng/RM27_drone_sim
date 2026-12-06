#!/usr/bin/env bash
# Board-side diagnostic only: original body mesh versus a bounds-matched solid.
# Cameras are omitted in both arms to isolate contact physics.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exp=$(dirname "$here")
root=$(realpath "$exp/../..")
review="$HOME/github_sync_20261130/RM27_drone_sim"
px="$HOME/px4_flip_recovery_20261120/harrier_closed_20261122"
bin="$px/build/px4_sitl_default/bin/px4"
[[ $# -ge 1 && $# -le 2 && "$1" =~ ^[a-z0-9_]+$ ]] || exit 2
variant="${2:-original}"
[[ "$variant" == original || "$variant" == yaw_reset || "$variant" == yaw_reset_settled ]] || exit 2
if [[ "$variant" == yaw_reset* ]]; then
    candidate="$here/build/harrier_board_yaw_reset"
    sha256sum --strict -c "$candidate/candidate.sha256"
    px="$candidate"
fi
d="$here/evidence/$1"
mkdir "$d"
exec 9<>"$exp/outbound_sitl/.lock"
flock -n 9 || { echo "Wait for the ongoing simulator trial"; exit 75; }
echo "1a646ccf02875a2272e4ebaa053b9b7f2f7616c50a06480aaae3ac1b90325ba1  $bin" | sha256sum --strict -c -
python3 - "$exp" "$root" "$d" <<'PY'
import json,math,struct,sys
from pathlib import Path
import xml.etree.ElementTree as ET
exp,repo,out=map(Path,sys.argv[1:])
w=ET.parse(exp/"hangar_front_tag/rm27_hangar_front_tag.sdf")
world=w.getroot().find("world")
aircraft=[p for p in world.findall("include") if p.findtext("name")=="Drone-Harrier"]
assert len(aircraft)==1
world.remove(aircraft[0])
for p in world.findall("plugin"):
    if p.get("name","").endswith("::Sensors"):
        world.remove(p)
w.write(out/"world.sdf")
m=ET.parse(repo/"rm27_sim/models/drone_harrier/model.sdf")
for link in m.getroot().findall("model/link"):
    for sensor in link.findall("sensor"):
        if sensor.get("type") in ("camera","depth_camera","rgbd_camera"):
            link.remove(sensor)
m.write(out/"mesh.sdf")
geom=m.getroot().find(".//collision[@name='gabel_body_collision']/geometry")
stl=(repo/"rm27_sim/models/gabel_airframe/meshes/gabel_collision.stl").read_bytes()
assert len(stl)==84+50*int.from_bytes(stl[80:84],"little")
vertices=[struct.unpack_from("<fff",stl,i+12+j*12) for i in range(84,len(stl),50) for j in range(3)]
r=max(math.hypot(x,y) for x,y,z in vertices)
lo,hi=min(p[2] for p in vertices),max(p[2] for p in vertices)
assert .03<r<.10 and abs(lo+hi)<1e-4
geom.remove(geom.find("mesh"))
solid=ET.SubElement(geom,"cylinder")
ET.SubElement(solid,"radius").text=str(r)
ET.SubElement(solid,"length").text=str(hi-lo)
m.write(out/"solid.sdf")
(out/"contact_proxy.json").write_text(json.dumps(dict(radius_m=r,height_m=hi-lo,verdict="diagnostic_only"),indent=2)+"\n")
PY
source "$root/env.sh"
set +u
source "$px/build/px4_sitl_default/rootfs/gz_env.sh"
set -u
export GZ_SIM_RESOURCE_PATH="$root/rm27_sim/models:$root/rm27_sim/models/rmuc_2027/meshes:${GZ_SIM_RESOURCE_PATH:-}"
export PX4_HARRIER_SERVO=1
unset PX4_HARRIER_YAW_RESET_CANDIDATE
specs=(mesh:90 solid:90 mesh:180 solid:180)
if [[ "$variant" == yaw_reset* ]]; then
    export PX4_HARRIER_YAW_RESET_CANDIDATE=1
    specs=(solid:90: solid:90:_repeat solid:180:)
fi
printf '%s\n' "$variant" > "$d/variant.txt"
unset GZ_IP
params=$(cat "$review/tools/flip_recovery/harrier/profile.json")
runner="$review/tools/flip_recovery/sweep/run_case.py"
if [[ "$variant" == yaw_reset_settled ]]; then
    python3 - "$runner" "$d/run_case_settled.py" <<'PYSETTLE'
from pathlib import Path
import sys
src, out = map(Path, sys.argv[1:])
s=src.read_text()
anchor='        mark("recovery")'+chr(10)
assert s.count(anchor)==1
s=s.replace(anchor, """        # On the board contact fixture, do not trigger merely because a
        # fixed boot interval passed; the model may still be spinning.
        def resting_for_trigger():
            recent = [r for r in truth if truth[-1][0]-r[0] <= .52]
            if len(recent)<15 or recent[-1][0]-recent[0][0] < .46:
                return False
            tilt=[r[-1] for r in recent]
            if max(tilt)-min(tilt)>.75 or min(tilt)<params['ENTRY_ANG']:
                return False
            for a,b in zip(recent,recent[1:]):
                dt=b[0]-a[0]
                qa,qb=a[5:9],b[5:9]
                norm=math.sqrt(sum(x*x for x in qa)*sum(x*x for x in qb))
                angle=math.degrees(2*math.acos(min(1.,abs(sum(x*y for x,y in zip(qa,qb)))/norm)))
                if not 0<dt<=.05 or angle/dt>8.:
                    return False
            return True
        wait(resting_for_trigger,55,"stable contact before recovery")
"""+anchor)
out.write_text(s)
PYSETTLE
    runner="$d/run_case_settled.py"
fi
for spec in "${specs[@]}"; do
  IFS=: read -r shape angle suffix <<< "$spec"
  python3 "$runner" --repo "$px" \
    --out "$d/${shape}_${angle}${suffix:-}" --instance 85 --airframe gz_x500_mono_cam \
    --world "$d/world.sdf" --model "$d/$shape.sdf" --entity Drone-Harrier \
    --tilt "$angle" --axis 90 --xy 23.70 8.06 --height .62 --startup-timeout 75 --params "$params" 9>&- || echo "Fixture $spec did not complete; see meta.json"
done
python3 "$review/tools/flip_recovery/sweep/score.py" "$d/scored" "$d"
