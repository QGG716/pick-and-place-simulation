#!/bin/bash
# 2026-12-05: after the shared-lower 0f (run_shared_lower.sh) finishes: fixed tree of COMMIT, native checks, then 0a
# (25 records x 1) with the 12-05 variants: kernel (payload_layout_implementation NATIVE_LIBRARY) and multi (+ 5c,
# multi_target_planning k 3, 4 processes per speculative target), and kernel_prepare (kernel + the existing C++ prepare,
# prepare_implementation NATIVE_LIBRARY, user decision C 2026-11-23); compared with 0a-no-fast of 2f0f63f. Paths quoted.
# VARIANTS overrides the list; SKIP_NATIVE=1 skips the native checks (a Python-only follow-up commit).
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}; WAIT=${WAIT:?WAIT required}
TREE=/home/jd/eco65-measure/20261205-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261205-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"
PY="$MAIN/.venv-workbench/bin/python"
until grep -q ALL_DONE_0F "$WAIT" 2>/dev/null; do sleep 60; done
mkdir -p "$Q"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
if [ -z "$SKIP_NATIVE" ]; then
O="$Q/native-checks"; mkdir -p "$O"
( cd "$TREE" && source /opt/ros/humble/setup.bash
  for mode in optimized reference; do
    timeout 3600 "$MAIN/build/moveit-dev14/m710_clearance_test" $mode > "$O/m710_clearance_test-$mode.log" 2>&1; echo "m710_clearance_test $mode exit $?" >> "$O/summary.log"
  done
  M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev14" PYTHONPATH="$TREE/src" timeout 3600 "$MAIN/.venv/bin/python" tools/check_eco65_single_carton_native.py \
    --output "$O/check_eco65_single_carton_native" > "$O/check_eco65_single_carton_native.log" 2>&1
  echo "check_eco65_single_carton_native exit $?" >> "$O/summary.log" )
fi
for v in ${VARIANTS:-kernel kernel_prepare multi}; do
  TREE="$TREE" CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261205_$v.json O="$Q/0a-$v" REPS=1 \
    "$S/run_0a.sh" > "$Q/0a-$v.log" 2>&1
  "$PY" "$S/compare_equiv.py" "$MAIN/outputs/software-gap-20261203/q20261204-2f0f63f/0a-no-fast" "$Q/0a-$v" \
    --output "$Q/0a-$v-compare.json" >> "$Q/0a-$v.log" 2>&1
done
echo ALL_DONE_20261205 >> "$Q/queue.log"
