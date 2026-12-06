#!/usr/bin/env bash
# One operator-equivalent Start after the single writer and SLAM Viewer are live.
set -euo pipefail
base=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$base"
[[ $# -ge 1 && $# -le 3 && "${2:-full}" =~ ^(full|single_tag|nested_tag|full_nested_tag)$ ]]
mode=stage1
if [[ "${3:-}" == --check ]]; then
    [[ "$1" =~ ^direct_f04_continuous_dry_[a-z0-9_]+$ ]]
    mode=stage1_check
elif [[ -z "${3:-}" ]]; then
    [[ "$1" =~ ^direct_f04_continuous_live_[a-z0-9_]+$ ]]
else
    exit 2
fi
d="$base/evidence/$1"
test ! -e "$d"
flock -n ../outbound_sitl/.lock -c true
(
    for _ in {1..230}; do
        if { [[ "$mode" == stage1 && -f "$d/flight_pid.txt" ]] ||
             [[ "$mode" == stage1_check && -s "$d/board_camera_ready" && -f "$d/timeline.jsonl" ]]; } &&
           xwininfo -root -tree 2>/dev/null |
           grep -F '"ORB-SLAM3: Current Frame"' >"$d/viewer_window.txt"; then
            [[ ! -e "$d/start.request" && ! -e "$d/start.accepted" ]]
            (set -C; printf '%s\n' "$1" >"$d/start.ready")
            mv -T --no-clobber "$d/start.ready" "$d/start.request"
            exit 0
        fi
        test ! -f "$d/launcher_exit_status.txt" || exit 1
        sleep .5
    done
    exit 1
) &
observer=$!
rc=0
bash "$base/stage2/continuous_launch.sh" "$1" "$mode" "${2:-full}" || rc=$?
if test -d "$d"; then printf '%s\n' "$rc" >"$d/launcher_exit_status.txt"; fi
obs_rc=0
wait "$observer" || obs_rc=$?
if test -d "$d"; then printf '%s\n' "$obs_rc" >"$d/start_viewer_observer_exit_status.txt"; fi
flock -n ../outbound_sitl/.lock -c true
exit "$rc"
