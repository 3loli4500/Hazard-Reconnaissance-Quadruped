#!/usr/bin/env bash
# Make the training dataset hrq_v2 (D-047): hrq_v1 plus images of small rocks.
# The rock images come from copies of hrq_worlds with other rock shapes and positions, so the model
# doesn't learn the demo world's own rocks. Run from the workspace root, sourced, after hrq_v1 was
# captured; close other simulators first. About 10 minutes.
# Usage: make_dataset_v2.sh <robot profile YAML> [images per layout, default 250] [datasets folder] [output name]
set -euo pipefail

profile=${1:?usage: make_dataset_v2.sh <robot profile YAML> [images] [datasets folder] [name]}
images=${2:-250}
datasets=${3:-$HOME/hrq_data/datasets}
out=$datasets/${4:-hrq_v2}
tools=src/hrq_tools
size_max_m=0.22                        # only small rocks: those are the ones taken for mines
declare -A rock_seed=([107]=21 [108]=22 [109]=23 [110]=24)   # object layout -> rock seed

[ ! -e "$out" ] || { echo "FAIL: $out exists already" >&2; exit 1; }
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

mkdir -p "$out"
cp -rl "$datasets/hrq_v1/images" "$datasets/hrq_v1/labels" "$out/"
rm -f "$out"/labels/*.cache
cp "$datasets/hrq_v1/manifest.jsonl" "$out/"
sed "s#^path:.*#path: $out#" "$datasets/hrq_v1/data.yaml" > "$out/data.yaml"

for layout in 107 108 109 110; do
  world=$work/world_$layout
  cp -r src/hrq_worlds "$world"
  sed -i "/^rocks:/,\$ { s/^  seed: .*/  seed: ${rock_seed[$layout]}/; s/^  size_max_m: .*/  size_max_m: $size_max_m/ }" \
    "$world/config/worlds/hrq_terrain/zones.yaml"
  ros2 run hrq_tools build_zone_models.py --ros-args \
    --params-file "$tools/config/build_zone_models.yaml" -p worlds_dir:="$world" > /dev/null 2>&1
  sed "s/layouts: \[107\]/layouts: [$layout]/" "$tools/config/capture_rocks.yaml" > "$work/c.yaml"
  ros2 run hrq_tools capture_dataset.py --worlds-dir "$world" --robot-profile "$profile" \
    --out "$work/$layout" --config "$work/c.yaml" --images "$images"
  cp "$work/$layout"/images/train/* "$out/images/train/"
  cp "$work/$layout"/labels/train/*.txt "$out/labels/train/"
  cat "$work/$layout/manifest.jsonl" >> "$out/manifest.jsonl"
done
echo "wrote $out ($(ls "$out/images/train" | wc -l) training images)"
