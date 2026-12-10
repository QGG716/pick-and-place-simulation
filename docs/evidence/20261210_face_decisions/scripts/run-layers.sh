#!/bin/bash
# Layer by layer L10-L4 at 20 mm, each layer with the layers above counted as unloaded (--start-layer = --layer)
cd "$(dirname "$0")/../.."
export M710_MOVEIT_INSTALL_PREFIX=$PWD/install/moveit-dev19 PYTHONPATH=src
PY="/home/jd/下载/code/eco65 pick and place/.venv-workbench/bin/python"
OUT=outputs/sim-face-layers-20261210/layers-gap20
for n in 10 9 8 7 6 5 4; do
  L=$(printf "L%02d" $n)
  "$PY" tools/simulate_eco65_face_release_layers.py --decisions-20261210 --start-layer $n --layer $n --output $OUT/$L > $OUT/$L.log 2>&1
  echo "$L $(tail -1 $OUT/$L.log)"
done
