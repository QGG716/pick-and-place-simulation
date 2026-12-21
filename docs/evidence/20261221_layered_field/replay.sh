#!/bin/bash
set -eu
export PYTHONPATH="$PWD/src" M710_MOVEIT_INSTALL_PREFIX="$(realpath install/moveit-dev24)" ROS_DOMAIN_ID=136 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
CFG=$(ls outputs/workbench/*20261221_layered*.calib*.json)
base=/home/jd/eco65-field/20261221-deb30df/outputs/single_carton
prefix=${1:?new run directory}
shift
mkdir -p "$prefix"
for pair in "$@"; do
  tag=${pair%-*}
  targets=${pair#*-}
  echo "=== $tag $(date +%T)"
  .venv-workbench/bin/python -u tools/replay_single_carton_record.py "$base"/"$tag"* --config "$CFG" --prewarm-workers --plan-cycle-entry --planning-deadline-s 90 --targets "$targets" --frozen-scene --output "$prefix/$tag" >"$prefix/$tag.log" 2>&1 || tail -12 "$prefix/$tag.log"
  tail -2 "$prefix/$tag.log" | cut -c1-220
done
