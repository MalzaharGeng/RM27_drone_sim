#!/usr/bin/env bash
# Only used by the opt-in outbound compatibility run. Flip stays disabled.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
candidate="$here/build/px4_flip_transport"
work="${SIM_RUN:?}/px4"
rc="$work/etc/init.d-posix/rcS"
[[ -f "$rc" && ! -L "$rc" && "$PWD" == "$work" ]]
python3 - "$rc" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
s = p.read_text()
marker = '\nnavigator start\n'
assert s.count(marker) == 1
assert 'flip_recovery start' not in s
p.write_text(s.replace(marker, marker+'\nflip_recovery start\n'))
log = p.parents[1]/'logging/logger_topics.txt'
with log.open('a') as f:
    f.write('vehicle_angular_velocity 20\nflip_recovery_status 0\nflip_recovery_control 0\n')
PY
export PX4_HARRIER_SERVO=1 PX4_PARAM_FLIP_EN=0
exec "$candidate/build/px4_sitl_default/bin/px4" "$@"
