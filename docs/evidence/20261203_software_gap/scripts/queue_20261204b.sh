#!/bin/bash
# 2026-12-04: continuation of queue_20261204.sh after its 0f cache verification was stopped (the verification in
# 2f0f63f compared worker bookkeeping; fixed in 750a01c, re-run by verify_cache.sh at the end of the chain).
# On the 2f0f63f tree (identical behaviour with the cache off or unverified): 0a-equiv, 0f (timing), 0a-new; then
# the marker the chained scripts wait for. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}
TREE=/home/jd/eco65-measure/20261204-$COMMIT
O="$MAIN/outputs/software-gap-20261203/q20261204-$COMMIT"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
CFG_NEW=outputs/workbench/single_carton.field_obsR_software_gap_20261204.json
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
TREE="$TREE" CFG="$CFG_BASE" O="$O/0a-equiv" REPS=1 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$O/0a-equiv.log" 2>&1
echo "$(date +%T) 0a-equiv done" >> "$O/queue.log"
mkdir -p "$O/0f"
for t in $TASKS; do
  out="$O/0f/$t"; [ -f "$out/batch-feasibility.json" ] && continue
  rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev14" PYTHONPATH="$TREE/src" ECO65_TIMING=1 ECO65_VERIFY_JOB_CACHE=0 \
     setsid timeout 1800 "$PY" tools/batch_feasibility.py "$rec" --config "$CFG_BASE" --output "$out" "${start[@]}" \
     --detach-end-precheck --job-cache > "$O/0f/$t.log" 2>&1)
  echo "$(date +%T) 0f $t exit $?" >> "$O/queue.log"
done
TREE="$TREE" CFG="$CFG_NEW" O="$O/0a-new" REPS=1 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$O/0a-new.log" 2>&1
echo ALL_DONE_Q20261204 >> "$O/queue.log"
