#!/usr/bin/env bash
# Start a permanent SITL profile in an isolated loopback-only namespace.
set -euo pipefail
base=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
[[ $# -ge 2 && $# -le 3 && "$1" =~ ^direct_f04_continuous_[a-z0-9_]+$ && "$2" =~ ^(stage1|stage1_check)$ && "${3:-full}" =~ ^(full|single_tag|nested_tag|full_nested_tag)$ ]]
export RM27_CONTINUOUS_PROFILE="${3:-full}"
[[ ! -e "$base/evidence/$1" ]]
export RM27_STAGE1_DRY=direct_f04_stage1_dry05
export RM27_VIEWER=1 RM27_VIO_BUILD=a06 RM27_EXCITATION=right_low RM27_F04_STAGE1=1
unset RM27_VIO_CONTINUITY_GUARD
if [[ "$RM27_CONTINUOUS_PROFILE" =~ ^(full|full_nested_tag)$ ]]; then
    export RM27_VIO_BUILD=a07 RM27_VIO_CONTINUITY_GUARD=1
    export RM27_GUARDED_DRY_PROOF="${RM27_GUARDED_DRY_PROOF:-direct_f04_continuous_dry_20261206_vio_guard02}"
fi
export RM27_DRY_PROOF=direct_f04_candidate_05
unset RM27_OUTBOUND_PLAN GZ_SIM_RESOURCE_PATH
cd "$base"
exec unshare --user --map-root-user --net -- bash -c '
    set -euo pipefail
    ip link set lo up
    ip link set lo multicast on
    ip route replace 224.0.0.0/4 dev lo
    export GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    exec bash "$1/stage2/continuous_sitl.sh" "$2" "$3"
' _ "$base" "$1" "$2"
