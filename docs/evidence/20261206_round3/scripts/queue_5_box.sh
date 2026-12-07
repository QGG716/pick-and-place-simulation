#!/bin/bash
# Round 3 5.2-5.5 timing on a quiet machine (after queue_3_*, the other session's queue_unseen.sh and queue_4_round3.sh):
#  box recovery per frame on the 54 field frames, 4 children, 3 repetitions: serial / pickle / shared memory,
#  without options (the round 2 baseline) and with early reject + vectorized inward_bound; scene build PYTHON vs
#  PYTHON_VECTORIZED (identity + time). Fixed tree of COMMIT; field UI guard; paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 2 ]; do sleep 10; done; }
others() { pgrep -f "queue_3_[0-9a-z_]*\.sh" >/dev/null || pgrep -f "queue_unseen\.sh" >/dev/null || pgrep -f "queue_4_round3\.sh" >/dev/null; }
while others; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206r3d-$COMMIT"
PY="$MAIN/.venv-workbench/bin/python"; SC="$MAIN/docs/evidence/20261206_round3/scripts"
CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261207.json
mkdir -p "$Q"; echo "$(date +%F' '%T) queue 5 start $COMMIT" >> "$Q/queue.log"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
RECS=$(cat "$MAIN/docs/evidence/20261206_round3/5_2_early_reject/records.txt")
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev18" PYTHONPATH="$TREE/src"
idle; (cd "$TREE" && "$PY" "$SC/check_box_transport.py" --config "$CFG" --processes 4 --repeat 3 --output "$Q/transport-base.json" $RECS > "$Q/transport-base.log" 2>&1)
idle; (cd "$TREE" && "$PY" "$SC/check_box_transport.py" --config "$CFG" --processes 4 --repeat 3 --options early,vec --output "$Q/transport-early-vec.json" $RECS > "$Q/transport-early-vec.log" 2>&1)
idle; (cd "$TREE" && "$PY" "$SC/check_scene_r3.py" --config "$CFG" --repeat 3 --output "$Q/scene.json" $RECS > "$Q/scene.log" 2>&1)
# batch_recheck_sweep PLAN_PROCESS: e2e fake IO on 978aac04 - 4 cartons with ECO65_VERIFY_RECHECK_SWEEP=1 (equivalence), then 6 cartons
# without verification (in-batch gap), variant 20261207_ui_sweep.
REC=/home/jd/eco65-field/20261205-78ac99f/outputs/single_carton/978aac04a2344cc2855c7a63be5f13e6
for spec in "sweep-verify 4 ECO65_VERIFY_RECHECK_SWEEP=1" "sweep 6 ECO65_E2E=1"; do
  set -- $spec; out="$Q/e2e-$1"; [ -f "$out/e2e-report.json" ] && continue; rm -rf -- "$out"; idle
  (cd "$TREE" && env "$3" setsid timeout 3000 "$PY" tools/e2e_fake_io_job.py "$REC" --config outputs/workbench/single_carton.field_obsR_software_gap_20261207_ui_sweep.json \
     --output "$out" --cartons "$2" --motion-scale 1 --label "$1" > "$out.log" 2>&1); echo "$(date +%T) e2e $1 exit $?" >> "$Q/queue.log"
  pkill -f "$TREE/install/moveit-dev18/lib/m710_moveit_backend/m710_moveit_worker" 2>/dev/null; sleep 5
done
"$PY" "$SC/compare_e2e.py" ui="$MAIN/outputs/software-gap-20261203/q20261206r3e-03edafa/after" ui_sweep="$Q/e2e-sweep" --output "$Q/e2e-sweep-compare.json" > "$Q/e2e-sweep-compare.log" 2>&1
echo ALL_DONE_QUEUE_5 >> "$Q/queue.log"
