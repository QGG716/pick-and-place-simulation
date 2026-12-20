#!/bin/bash
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
export PYTHONPATH="$PWD/src" ROS_DOMAIN_ID=117 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24"
py=.venv-workbench/bin/python
d=docs/evidence/20261220_layered_r3
"$py" "$d/make_variant.py"
# Use fresh names: never overwrite prior evidence. Frozen source required throughout replay.
"$py" "$d/replay.py" layered outputs/r3-new-paired
"$py" "$d/replay.py" layered outputs/r3-new-r2-control --disable direct_lazy_poses
"$py" "$d/chain.py" outputs/r3-new-chain
"$py" "$d/replay.py" preset outputs/r3-new-static --only e324c69d-0
"$py" "$d/profile_run.py" outputs/r3-new-repeats --only 233b7ef0-1 53f19ce0-2 b3107332-1 02c15f23-0 02c15f23-2 79ad42bb-0 e742db60-1 a5e384e8-0 06e49d08-0 06e49d08-1 b94860c7-0 470c5790-1 6264ddda-0 aa9afe8c-0 33a9878f-0 ff7f0319-0
"$py" "$d/profile_run.py" outputs/r3-new-static-repeats --only e324c69d-0 --mode preset
