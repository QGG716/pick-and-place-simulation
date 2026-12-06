#!/bin/bash
# Round 3 3.2 rerun (queue_3_4): the same before/after e2e runs with the restock fixed (queue_3_2 runs ended after one batch).
# Round 3 task 3.2: end-to-end fake-IO batch job on the real planner (tools/e2e_fake_io_job.py), field record 978aac04
# (job eb2f57f6), 6 cartons (3 batches of 2 expected), motion at field speed (scale 1). Starts after queue 3.1.
#  before: merged variant 20261207 (record-only audits in a UI-process thread, rejected-contact evidence in a UI thread, no gc)
#  after:  20261207_ui (record_only_audits.runner PLAN_PROCESS, rejected_contact_evidence.writer CHILD_PROCESS, ui_gc COLLECT_FREEZE)
MAIN="/home/jd/下载/code/eco65 pick and place"
# The planning process of the e2e job (python -m unloading_sim.workbench.single_carton.plan_process) is not a field UI.
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
while pgrep -f "queue_3_3_fill\.sh" >/dev/null; do sleep 30; done

COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206r3e-$COMMIT"
PY="$MAIN/.venv-workbench/bin/python"
REC=/home/jd/eco65-field/20261205-78ac99f/outputs/single_carton/978aac04a2344cc2855c7a63be5f13e6
mkdir -p "$Q"; echo "$(date +%F' '%T) queue 3.4 (3.2 rerun) start $COMMIT" >> "$Q/queue.log"
idle
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev18"
run() {  # run LABEL CFG
  local out="$Q/$1"; [ -f "$out/e2e-report.json" ] && return; rm -rf -- "$out"; idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" setsid timeout 3000 "$PY" tools/e2e_fake_io_job.py "$REC" --config "$2" --output "$out" \
     --cartons ${CARTONS:-6} --motion-scale ${SCALE:-1} --label "$1" > "$out.log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then pkill -TERM -f "e2e_fake_io_job.py $REC"; sleep 3; pkill -KILL -f "e2e_fake_io_job.py $REC"; echo "$(date +%T) killed $1: field UI started" >> "$Q/guard.log"; fi
    sleep 2
  done
  wait "$pid"; echo "$(date +%T) $1 exit $?" >> "$Q/queue.log"
  pkill -f "$TREE/install/moveit-dev18/lib/m710_moveit_backend/m710_moveit_worker" 2>/dev/null; sleep 5
}
run before outputs/workbench/single_carton.field_obsR_software_gap_20261207.json
run after outputs/workbench/single_carton.field_obsR_software_gap_20261207_ui.json
"$PY" "$MAIN/docs/evidence/20261206_round3/scripts/compare_e2e.py" before="$Q/before" after="$Q/after" --output "$Q/compare.json" > "$Q/compare.log" 2>&1
echo ALL_DONE_3_4 >> "$Q/queue.log"
