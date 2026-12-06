#!/bin/bash
# User decision 2026-12-06 "整块不加，且箱间复核先不做": 0f (25 frames, batch_feasibility) with
#  1 single_carton.field_obsR_software_gap_20261207_unseen (= 20261207 + hidden_behind_taken NOT_ADDED, debug mode as in 20261207),
#    compared with queue 3.1's 0f-merged (20261207, same code with the switch absent)
#  2 _nodebug (debug_near_target_obstacles DISABLED, switch absent) and _unseen_nodebug (DISABLED, NOT_ADDED):
#    the rule without the 11-24 debug removal
#  3 directed pytest (new tests and the batch tests)
# Starts only after the round-3 queues 3.1 / 3.2 have ended (they measure timing); field UI guard; fixed worktree of COMMIT.
MAIN="/home/jd/下载/code/eco65 pick and place"
# the planning process of batch_preplan_process (python -m ...single_carton.plan_process, also started by fake-IO smokes)
# is not the field UI; a field UI that uses it is still matched by its own command line
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton\.plan_process" | grep -q .; }
others() { pgrep -f "queue_3_[0-9a-z_]*\.sh" >/dev/null; }
idle() { while ui || others; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
COMMIT=${COMMIT:?COMMIT required}
TREE=/home/jd/eco65-measure/20261206-unseen-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206u-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
REF="$MAIN/outputs/software-gap-20261203/q20261206r3a-93e5b9c/0f-merged"
PFX=moveit-dev18
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
mkdir -p "$Q"; echo "$(date +%F' '%T) queue unseen waiting $COMMIT" >> "$Q/queue.log"
idle
echo "$(date +%F' '%T) queue unseen start" >> "$Q/queue.log"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PFX"
batch() {  # batch OUT CFG RECORD-TASK extra-args...
  local out="$1" cfg="$2" t="$3"; shift 3
  [ -f "$out/batch-feasibility.json" ] && return
  local rec start=(); rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1)
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; mkdir -p "$(dirname "$out")"; idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 2400 "$PY" tools/batch_feasibility.py "$rec" --config "$cfg" \
     --output "$out" "${start[@]}" "$@" > "$out.log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then kill -TERM -- -"$pid" 2>/dev/null; pkill -TERM -f "batch_feasibility.py $rec"; sleep 2; pkill -KILL -f "batch_feasibility.py $rec"; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard.log"; rm -rf -- "$out"; fi
    sleep 1
  done
  wait "$pid"; echo "$(date +%T) $out exit $?" >> "$Q/run.log"
}
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
for name in unseen nodebug unseen_nodebug; do
  for t in $TASKS; do batch "$Q/0f-$name/$t" "${V}_$name.json" "$t"; done
done
"$PY" "$R/compare_0f.py" "$REF" "$Q/0f-unseen" --src "$TREE/src" --output "$Q/0f-unseen-vs-merged.json" >> "$Q/queue.log" 2>&1
"$PY" "$R/compare_0f.py" "$Q/0f-nodebug" "$Q/0f-unseen_nodebug" --src "$TREE/src" --output "$Q/0f-unseen_nodebug-vs-nodebug.json" >> "$Q/queue.log" 2>&1
"$PY" "$S/summarize_0f.py" merged="$REF" unseen="$Q/0f-unseen" nodebug="$Q/0f-nodebug" unseen_nodebug="$Q/0f-unseen_nodebug" \
  --output "$Q/0f-summary.json" > "$Q/0f-summary.log" 2>&1
idle
(cd "$TREE" && PYTHONPATH="$TREE/src" timeout 1800 "$PY" -m pytest -q -p no:cacheprovider tests/test_batch_unseen_behind_20261206.py \
   tests/test_software_gap_20261203.py tests/test_software_gap_round2_20261205.py tests/test_continuous_job.py > "$Q/pytest-directed.log" 2>&1)
echo "pytest exit $?" >> "$Q/queue.log"
echo "$(date +%F' '%T) ALL_DONE_UNSEEN" >> "$Q/queue.log"
