#!/usr/bin/env bash
# From a prepared development tree. No camera, robot, field UI or field configuration writes.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
D=docs/evidence/20261220_layered_r6
R=docs/evidence/20261220_layered_r5
T=docs/evidence/20261220_layered_r3
py=.venv-workbench/bin/python
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-149}" M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24"
export PYTHONPATH="$PWD/src:$PWD/$D:$PWD/$R:$PWD/$T:$PWD" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
test -x "$py"
test -d "$M710_MOVEIT_INSTALL_PREFIX"
test -f outputs/workbench/layered-r5.json
O=$(mktemp -d outputs/r6-XXXXXXXX)
echo "$O"
"$py" "$D/make_variant.py"
bash "$R/check.sh" | tee "$O/regression.log"
"$py" -m pytest -q -o pythonpath= -p no:cacheprovider tests/test_eco65_round6.py | tee "$O/new-tests.log"
"$py" -m pytest -q -o pythonpath= -p no:cacheprovider tests/test_layered_fifth_round_20261220.py \
 tests/test_viewer_failure_paths_20261210.py tests/test_single_carton_scene_motion.py \
 tests/test_single_carton_blocker_viewer.py | tee "$O/viewer-tests.log"
record=(--record-keys e324c69d-0 b3107332-1)
"$py" "$R/bench.py" "$O/base" r5 "${record[@]}" | tee "$O/base.log"
ECO65_TIMING=1 "$py" "$D/profile6.py" "$O/profile" | tee "$O/profile.log"
"$py" "$D/profile_report.py" "$O"
"$py" "$D/chain6.py" "$O/blind" r6 --height-only --only e324c69d-0 synthetic-3 b3107332-1 6264ddda-0 53f19ce0-2 | tee "$O/blind.log"
"$py" "$D/chain6.py" "$O/three" r6 --only synthetic-3 | tee "$O/three.log"
"$py" "$D/chain6.py" "$O/control" r6-return | tee "$O/control.log"
"$py" "$D/sweep6.py" "$O/sweeps.json" | tee "$O/sweeps.log"
"$py" "$D/bench6.py" "$O/study" r6 r6-fast r6-strict --record e324c69d-0 b3107332-1 | tee "$O/study.log"
"$py" "$D/chain6.py" "$O/warm" r6 r6-return --warmup --repeats 3 | tee "$O/warm.log"
"$py" "$D/bench6.py" "$O/timing" r6-strict r6 --repeats 3 --only e324c69d-0 06e49d08-0 06e49d08-1 \
 470c5790-1 cf821db5-1 b94860c7-0 ff7f0319-0 6264ddda-0 | tee "$O/timing.log"
"$py" "$D/faults.py" "$O/faults" | tee "$O/faults.log"
"$py" "$D/bench6.py" "$O/background" r6 --all-record | tee "$O/background.log"
"$py" "$D/withdraw6.py" "$O/withdraw-verified" | tee "$O/withdraw-verified.log"
"$py" "$D/bench6.py" "$O/strict" r6-fast r6 --repeats 3 --only e324c69d-0 06e49d08-0 06e49d08-1 470c5790-1 cf821db5-1 | tee "$O/strict.log"
"$py" "$D/faults.py" "$O/permit-recheck" hard_offset small_offset slow_direct | tee "$O/permit-recheck.log"
"$py" "$D/positions6.py" "$O"
"$py" "$D/chains_report.py" "$O" 3
"$py" "$D/study_report.py" "$O"
"$py" "$D/record_report.py" "$O"
"$py" "$D/verify_viewer.py" "$O" > "$O/viewer-check.json"
"$py" "$D/report6.py" "$O"
