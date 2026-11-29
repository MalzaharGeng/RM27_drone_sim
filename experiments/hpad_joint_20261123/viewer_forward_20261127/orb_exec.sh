#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[[ -r "$HAR_KF_LIB" && "$HAR_KF_LIB" == "$here/"* ]]
export LD_PRELOAD="$HAR_KF_LIB${LD_PRELOAD:+:$LD_PRELOAD}"
if [[ "${HAR_KF_RECORD:-0}" == 1 ]]; then
  [[ -n "${HAR_KF_TRACE:-}" ]]
  set -- "$@" -p "record_dir:=${HAR_KF_TRACE%/*}/recording"
fi
node="$here/../tag_first/node_build/stereo_inertial_sim_node"
if [[ "${HAR_TIMING_NODE:-0}" == 1 ]]; then
  node="$here/node_build/stereo_inertial_sim_node"
  [[ -x "$node" ]]
  export HAR_NATIVE_RX="${HAR_KF_TRACE%/*}/native_stereo_rx.csv"
  sha256sum "$node" > "${HAR_KF_TRACE%/*}/timing_node.sha256"
fi
if [[ -n "${DUAL_SWAP_PROBE:-}" ]]; then
  export DUAL_SWAP_LOG="${HAR_KF_TRACE%/*}/slam_swaps.csv"
  printf 'api,pid,mono_s,swaps,rate_hz\n' > "$DUAL_SWAP_LOG"
  export LD_PRELOAD="$DUAL_SWAP_PROBE:$LD_PRELOAD"
fi
if [[ -n "${HAR_VIO_CORES:-}" ]]; then
  (taskset -c "$HAR_VIO_CORES" grep '^Cpus_allowed_list:' /proc/self/status) > "${HAR_KF_TRACE%/*}/vio_cpu.txt"
  exec taskset -c "$HAR_VIO_CORES" "$node" "$@"
fi
exec "$node" "$@"
