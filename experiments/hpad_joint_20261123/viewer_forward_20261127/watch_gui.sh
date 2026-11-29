#!/usr/bin/env bash
set -e -o pipefail
base=$(cd "$(dirname "${BASH_SOURCE[0]}")/../dual_view_20261127" && pwd)
d=${1:?run directory containing partition}
hz=${DUAL_GUI_HZ:-18}
[[ "$hz" =~ ^(1[5-9]|2[0-9]|30)$ ]] || exit 2

source "$HOME/drone_sim/env.sh"
set +u
source "$HOME/drone_sim/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh"
export GZ_PARTITION=$(cat "$d/partition")

# Build a separate pacer so the ORB-SLAM3 swap library stays unchanged.
cc -O2 -shared -fPIC -o "$d/gazebo_swap_paced.so" "$base/swap.c" -ldl
sed -e 's|<width>960</width>|<width>1280</width>|' \
    -e 's|<height>540</height>|<height>720</height>|' \
    "$base/gazebo_watch.config" > "$d/watch_gui.config"
printf 'api,pid,mono_s,swaps,rate_hz\n' > "$d/gui_swaps.csv"
exec setsid taskset -c 28,29 env QT_QUICK_BACKEND=opengl QSG_RHI_BACKEND=opengl \
  DUAL_SWAP_MAX_HZ="$hz" DUAL_SWAP_LOG="$d/gui_swaps.csv" \
  LD_PRELOAD="$d/gazebo_swap_paced.so" \
  gz sim -g --render-engine-gui ogre --gui-config "$d/watch_gui.config"
