#!/bin/bash
# 5f (2026-12-04): the 12-02 field variant + detach_end_precheck only, on the 5 records whose first-choice target
# failed in the 0a baseline (0b), 3 repetitions, fixed tree of COMMIT, after scene_4f.sh. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}
Q="$MAIN/outputs/software-gap-20261203/q20261204-$COMMIT"
until grep -q ALL_DONE_4F "$Q/scene_4f.log" 2>/dev/null; do sleep 60; done
TREE=/home/jd/eco65-measure/20261204-$COMMIT CFG=outputs/workbench/single_carton.field_obsR_20261202_plus_5f_20261204.json \
  O="$Q/0a-5f" REPS=3 TASKS="0289b141 3d6ec7b8 420ff275 ee697260 f3af28e1" \
  "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$Q/0a-5f.log" 2>&1
echo ALL_DONE_5F >> "$Q/0a-5f.log"
