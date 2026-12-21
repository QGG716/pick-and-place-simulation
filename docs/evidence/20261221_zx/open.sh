#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../../.."
tree=/home/jd/eco65-field/20261221-6ef8dfe
export M710_MOVEIT_INSTALL_PREFIX="$(realpath install/moveit-dev24)" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec .venv-workbench/bin/python -u tools/view_field_failures_in_sim.py --tree "$tree" --review-set "$here/selection.json" --review-replays "$PWD/outputs/zx/replays" \
 --alternate-record "$HOME/下载/code/eco65 pick and place/outputs/eco65-7eb37f43-analysis/top-x-offline/report" --size 1640x970 "$@"
