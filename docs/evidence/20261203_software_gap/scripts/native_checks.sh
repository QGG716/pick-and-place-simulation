#!/bin/bash
# AGENTS 11-16 section 7 directed native checks (2026-12-04), after the measurement queues (ALL_DONE_5F).
# Native code is unchanged in this task; run on the fixed tree of COMMIT with the measurement install. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}
TREE=/home/jd/eco65-measure/20261204-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261204-$COMMIT"
O="$Q/native-checks"; mkdir -p "$O"
until grep -q ALL_DONE_5F "$Q/0a-5f.log" 2>/dev/null; do sleep 60; done
while pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; do sleep 60; done
cd "$TREE"
for mode in optimized reference; do
  timeout 3600 "$MAIN/build/moveit/m710_clearance_test" $mode > "$O/m710_clearance_test-$mode.log" 2>&1; echo "m710_clearance_test $mode exit $?" >> "$O/summary.log"
done
PYTHONPATH="$TREE/src" timeout 3600 "$MAIN/.venv/bin/python" tools/check_eco65_single_carton_native.py \
  --output "$O/check_eco65_single_carton_native" > "$O/check_eco65_single_carton_native.log" 2>&1
echo "check_eco65_single_carton_native exit $?" >> "$O/summary.log"
echo ALL_DONE_NATIVE >> "$O/summary.log"
