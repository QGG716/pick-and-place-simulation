#!/bin/bash
# 2026-12-10 user decisions: layer by layer L4-L11 at 20 mm, then the continuous top-down run (sequential, one planner at a time)
cd "$(dirname "$0")/../.."
export M710_MOVEIT_INSTALL_PREFIX=$PWD/install/moveit-dev19 PYTHONPATH=src
PY="/home/jd/下载/code/eco65 pick and place/.venv-workbench/bin/python"
OUT=outputs/sim-face-layers-20261210
mkdir -p $OUT/layers-gap20
for n in 11 10 9 8 7 6 5 4; do
  L=$(printf "L%02d" $n)
  "$PY" tools/simulate_eco65_face_release_layers.py --decisions-20261210 --start-layer $n --layer $n --output $OUT/layers-gap20/$L > $OUT/layers-gap20/$L.log 2>&1
  echo "$L $(tail -1 $OUT/layers-gap20/$L.log)"
done
"$PY" tools/simulate_eco65_face_release_layers.py --decisions-20261210 --output $OUT/full-gap20 > $OUT/full-gap20.log 2>&1
echo "full $(tail -1 $OUT/full-gap20.log)"
