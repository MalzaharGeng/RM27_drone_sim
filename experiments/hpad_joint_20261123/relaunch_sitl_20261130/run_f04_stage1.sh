#!/usr/bin/env bash
# Make only loopback visible to SITL, DDS, Gazebo and the heartbeat helper.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[[ $# == 2 && "$1" =~ ^[a-z0-9_]+$ && "$2" =~ ^stage1(_check)?$ ]]
cd "$here"
exec unshare --user --map-root-user --net -- bash -c '
    set -euo pipefail
    ip link set lo up
    ip link set lo multicast on
    ip route replace 224.0.0.0/4 dev lo
    export GZ_IP=127.0.0.1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    export RM27_F04_STAGE1=1 RM27_VIEWER=1 RM27_VIO_BUILD=a06 RM27_EXCITATION=right_low
    export RM27_DRY_PROOF=direct_f04_candidate_05
    unset RM27_OUTBOUND_PLAN
    exec bash "$1/check_direct_preflight.sh" "$2" "$3"
' _ "$here" "$@"
