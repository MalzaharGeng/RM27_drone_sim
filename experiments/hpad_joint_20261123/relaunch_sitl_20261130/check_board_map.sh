#!/usr/bin/env bash
# Offline snapshot then fresh-process board-side visual geometry verification.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
exp=$(dirname "$here")
[[ $# == 1 && "$1" =~ ^[a-z0-9_]+$ ]] || exit 2
d="$here/evidence/$1"
mkdir "$d"
b="$here/build/board_map_probe"
fixture="$here/evidence/net_fixture_retime_b06"
render="$here/evidence/stereo_board_a02"
sha256sum --strict -c "$b/inputs.sha256"
export LD_PRELOAD="$exp/viewer_forward_20261127/libORB_SLAM3.so"
voc="$HOME/ORB_SLAM3/Vocabulary/ORBvoc.txt"
stop=$(python3 -c 'import json,sys; print(36/json.load(open(sys.argv[1]))["prefix_rate"])' "$fixture/fixture.json")
timeout 70 "$b/board_map_probe" snapshot "$voc" "$fixture/recording" "$stop" "$d" > "$d/capture.log" 2>&1
map_id=$(python3 -c 'import csv,sys; print(next(csv.DictReader(open(sys.argv[1])))["map_id"])' "$d/snapshot.csv")
cp "$fixture/recording/settings.yaml" "$d/loaded.yaml"
printf '\nSystem.LoadAtlasFromFile: "map"\n' >> "$d/loaded.yaml"
cd "$d"
sha256sum map.osa loaded.yaml > stored_map.sha256
timeout 34 "$b/board_map_probe" locate "$voc" "$d/loaded.yaml" "$map_id" \
 "$render/ground_tilt_left.png" "$render/ground_tilt_right.png" \
 "$render/ground_upright_left.png" "$render/ground_upright_right.png" \
 "$render/board_hover_left.png" "$render/board_hover_right.png" > "$d/locate.log" 2>&1
