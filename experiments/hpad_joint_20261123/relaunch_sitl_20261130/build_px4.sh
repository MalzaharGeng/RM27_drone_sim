#!/usr/bin/env bash
# Build separately from both frozen input trees. No device targets.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exp=$(dirname "$here")
root=$(realpath "$exp/../..")
source_root="$HOME/px4_flip_recovery_20261120/buildrepo"
verified="$HOME/px4_flip_recovery_20261120/harrier_closed_20261122/sources"
candidate="$here/build/px4_flip_transport"
[[ $(git -C "$source_root" rev-parse HEAD) == 8313a4a342374d867518e8b4de97cfdabecfe7c0 ]]
[[ $# == 0 ]] || exit 2
mkdir -p "$here/build"
mkdir "$candidate"
rsync -a --exclude=/build/ --exclude=/.vscode/ "$source_root/" "$candidate/"
# Install the exact verified Harrier portions and the frozen diagnostic
# build's four translation units; no new estimator tunings.
copied=(
    src/modules/flip_recovery/{FlipRecovery.cpp,FlipRecovery.hpp}
    src/modules/simulation/gz_bridge/{GZMixingInterfaceESC.cpp,GZMixingInterfaceESC.hpp}
)
for f in "${copied[@]}"; do cp "$verified/${f##*/}" "$candidate/$f"; done
transport=(
    src/modules/ekf2/EKF/aid_sources/external_vision/ev_height_control.cpp
    src/modules/simulation/gz_bridge/GZBridge.cpp
    src/modules/uxrce_dds_client/uxrce_dds_client.cpp
    src/lib/timesync/Timesync.cpp
)
(
    cd "$exp/height20/px4_ned"
    sha256sum -c - <<'LOCK'
e8b5f7c10643c46d66904467ce3cac2ce96d186dc28b16cec9c74cab97ec3378  GZBridge.cpp
c2df755d254e38dd0a97e6711fa0ff6dd73573c6a011e5bff138bee324a20c5e  Timesync.cpp
ebb15024ccd7edd54cb02bb513194f01eb8f9387716330d2e0bbed1fa7cda15e  uxrce_dds_client.cpp
665c18495dc45e1a0ebd39eab803953c7b5348547a2245fbd70b86e51dc0bef4  ev_height_control.cpp
LOCK
)
for f in "${transport[@]}"; do cp "$exp/height20/px4_ned/${f##*/}" "$candidate/$f"; done
cp "$root/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4010_gz_x500_mono_cam" \
    "$candidate/ROMFS/px4fmu_common/init.d-posix/airframes/"
python3 - "$candidate/src/modules/uxrce_dds_client/dds_topics.yaml" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
text = p.read_text()
marker = '  - topic: /fmu/out/message_format_response'
assert text.count(marker) == 1
assert '/fmu/out/manual_control_switches\n' not in text
p.write_text(text.replace(marker, '''  - topic: /fmu/out/manual_control_switches
    type: px4_msgs::msg::ManualControlSwitches

  - topic: /fmu/out/vehicle_angular_velocity
    type: px4_msgs::msg::VehicleAngularVelocity
    rate_limit: 50.

''' + marker))
PY
source "$root/env.sh"
export CCACHE_BASEDIR="$candidate"
make -C "$candidate" -j "${RM27_PX4_BUILD_JOBS:-6}" px4_sitl_default
(
    cd "$candidate"
    sha256sum "${copied[@]}" "${transport[@]}" \
        src/modules/uxrce_dds_client/dds_topics.yaml \
        ROMFS/px4fmu_common/init.d-posix/airframes/4010_gz_x500_mono_cam \
        build/px4_sitl_default/bin/px4 > rm27_candidate.sha256
)
