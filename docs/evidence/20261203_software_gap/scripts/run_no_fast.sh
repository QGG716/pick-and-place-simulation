#!/bin/bash
# 2026-12-04: 0a with the 12-04 variant without fast_planning (5a, 4e, 5f, 5d, 4c on; fast tier pending the user),
# 25 records x 1, fixed tree of COMMIT, after native_checks.sh. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}
Q="$MAIN/outputs/software-gap-20261203/q20261204-$COMMIT"
until grep -q ALL_DONE_NATIVE "$Q/native-checks/summary.log" 2>/dev/null; do sleep 60; done
TREE=/home/jd/eco65-measure/20261204-$COMMIT CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261204_no_fast.json \
  O="$Q/0a-no-fast" REPS=1 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$Q/0a-no-fast.log" 2>&1
echo ALL_DONE_NO_FAST >> "$Q/0a-no-fast.log"
