#!/usr/bin/env bash
# Prepared offline tree only. Do not start a field session, device process or UI.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
here=docs/evidence/20261220_layered_r5
old=docs/evidence/20261220_layered_r3
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-165}" M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH="$PWD/src:$PWD/$old"
py=.venv-workbench/bin/python
test -e outputs/workbench/layered-r4.json
test -x "$py"
test -d "$M710_MOVEIT_INSTALL_PREFIX"
root=$(mktemp -d outputs/r5-XXXXXXXX)
echo "$root"
"$py" "$here/make_variant.py"
bash "$here/check.sh" | tee "$root/regression.log"
"$py" "$here/bench.py" "$root/r4" r4 --repeats 3 | tee "$root/r4.log"
"$py" "$old/chain.py" "$root/return" --variant layered-r4.json | tee "$root/return.log"
"$py" "$here/bench.py" "$root/order" r5-order --repeats 3 | tee "$root/order.log"
"$py" "$here/bench.py" "$root/compact" r5-compact | tee "$root/compact.log"
"$py" "$here/bench.py" "$root/full" r5 --profile-all --repeats 3 | tee "$root/full.log"
"$py" "$here/linked.py" "$root/linked" "$root/return" --repeats 3 | tee "$root/linked.log"
"$py" "$here/bench.py" "$root/tuned" r5 --record-keys e324c69d-0 b3107332-1 | tee "$root/tuned.log"
"$py" "$here/bench.py" "$root/off" r5-off | tee "$root/off.log"
"$py" "$here/bench.py" "$root/record-r4" r4 --record-worker --only 6264ddda-0 e324c69d-0
"$py" "$here/bench.py" "$root/compact-recheck" r5-compact --only 17d0fe97-3 06e49d08-0
"$py" "$here/sweeps.py" "$root/sweeps-v2.json"
"$py" "$here/drop_sweep.py" "$root/linked"
"$py" "$here/withdrawal.py" "$root"
"$py" "$here/positions.py" "$root"
"$py" "$here/audit.py" "$root"
"$py" "$here/report.py" "$root/results.json" "$root/report.md"
"$py" "$here/verify_viewer.py" "$root" > "$root/viewer-check.json"
bash "$here/capture.sh" "$root"
echo "$root/report.md"
