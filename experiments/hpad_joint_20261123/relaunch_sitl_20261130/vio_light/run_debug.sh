#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 2 ]]; then
    echo "Usage: bash run_debug.sh RUNTIME RUN_ID [--check]" >&2
    exit 2
fi
cd "$1"
shift
[[ -f .rm27-vio-light ]] || { echo "Not an isolated a09 runtime" >&2; exit 2; }
[[ $# -ge 1 && $# -le 2 && "$1" =~ ^[a-z0-9_]+$ && "${2:-}" =~ ^(--check)?$ ]] || {
    echo "Usage: RM27_VIO_DEBUG_VIEWER=1 bash run_debug.sh RUNTIME RUN_ID [--check]" >&2
    exit 2
}
dry="direct_f04_continuous_dry_$1"
live="direct_f04_continuous_live_$1"
export RM27_VIO_DEBUG_VIEWER="${RM27_VIO_DEBUG_VIEWER:-0}"
[[ "$RM27_VIO_DEBUG_VIEWER" =~ ^[01]$ ]] || { echo "RM27_VIO_DEBUG_VIEWER must be 0 or 1" >&2; exit 2; }
if [[ "$RM27_VIO_DEBUG_VIEWER" == 1 ]]; then
    xwininfo -root >/dev/null 2>&1 || { echo "Open this in WSL with WSLg/X11 available." >&2; exit 2; }
fi
if [[ -f .rm27-sitl-version && $(cat .rm27-sitl-version) == v2.3.0 ]]; then
    # The release defaults to 5 Hz; 0 is the matched full-rate A/B control.
    export RM27_BOOTSTRAP_POST_HZ="${RM27_BOOTSTRAP_POST_HZ:-5}"
    [[ "$RM27_BOOTSTRAP_POST_HZ" =~ ^(0|5)$ ]] || {
        echo "RM27_BOOTSTRAP_POST_HZ must be 0 or 5" >&2; exit 2;
    }
elif [[ "${RM27_BOOTSTRAP_POST_HZ:-0}" != 0 ]]; then
    echo "Install the v2.3.0 SITL runtime to enable auxiliary stereo throttling." >&2
    exit 2
fi
export RM27_ALL_ROUTES=1 RM27_TOF_AID=1 RM27_TOF_OBSERVE=0
export RM27_ORB_FRAME_BIAS=1 RM27_VIBA2_EXCITATION=1 RM27_VIBA2_RECORD=0
unset RM27_GUARDED_DRY_PROOF
for f in stage2/run_continuous_once.sh stage2/continuous_launch.sh stage2/continuous_sitl.sh direct_vio_entry.sh; do
    bash -n "$f"
done
sha256sum --status -c build/direct_vio_a09/inputs.sha256
echo "Dry audit: $dry (Viewer=$RM27_VIO_DEBUG_VIEWER)"
rc=0
bash stage2/run_continuous_once.sh "$dry" full_nested_tag --check || rc=$?
if [[ -s "evidence/$dry/timeline.jsonl" ]]; then python3 -B audit_f04_run.py "evidence/$dry"; fi
[[ "$rc" == 0 && -s "evidence/$dry/start_stereo_readiness.txt" ]]
python3 - "evidence/$dry/flight_audit.json" <<'PY'
import json,sys
with open(sys.argv[1]) as f:
    report=json.load(f)
assert report["verdict"]=="PASS" and report["checks"]["all_motors_zero"] and report["checks"]["tof_preflight"]
PY
if [[ "$RM27_VIO_DEBUG_VIEWER" == 1 ]]; then
    [[ -s "evidence/$dry/viewer_window.txt" ]] || { echo "No visible ORB Current Frame window was observed." >&2; exit 1; }
else
    [[ ! -e "evidence/$dry/viewer_window.txt" ]]
fi
[[ "${2:-}" != --check ]] || exit 0
export RM27_GUARDED_DRY_PROOF="$dry"
echo "Powered SITL: $live (Viewer=$RM27_VIO_DEBUG_VIEWER)"
rc=0
bash stage2/run_continuous_once.sh "$live" full_nested_tag || rc=$?
if [[ -s "evidence/$live/timeline.jsonl" ]]; then
    python3 -B stage2/continuous_audit.py "evidence/$live"
    python3 - "evidence/$live/continuous_audit.json" <<'PY'
import json,sys
with open(sys.argv[1]) as f:
    r=json.load(f)
print(r["verdict"],r["first_failure"] or "")
sys.exit(r["verdict"]!="PASS")
PY
fi
exit "$rc"
