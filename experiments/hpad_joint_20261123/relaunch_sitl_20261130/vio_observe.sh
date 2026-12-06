#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build="$here/build/vio_isolation"
unset RM27_ATLAS_CANDIDATE
if [[ "${OUTBOUND_GROUND_ATLAS:-0}" == 1 ]]; then
  build="$here/build/vio_isolation_atlas"
  export RM27_ATLAS_CANDIDATE=1
fi
variant="$build/stereo_inertial_sim_node"
export LD_PRELOAD="$HAR_KF_LIB:${DUAL_SWAP_PROBE:?}${LD_PRELOAD:+:$LD_PRELOAD}"
export HAR_NATIVE_RX="$SIM_RUN/native_stereo_rx.csv"
export DUAL_SWAP_LOG="$SIM_RUN/slam_swaps.csv"
export RM27_ISOLATION_DIR="$SIM_RUN"
printf 'api,pid,mono_s,swaps,rate_hz\n' > "$DUAL_SWAP_LOG"
sha256sum "$variant" > "$SIM_RUN/timing_node.sha256"
cp "$build/inputs.sha256" "$SIM_RUN/isolation_inputs.sha256"
taskset -c "$HAR_VIO_CORES" grep '^Cpus_allowed_list:' /proc/self/status > "$SIM_RUN/vio_cpu.txt"
exec taskset -c "$HAR_VIO_CORES" "$variant" "$@"
