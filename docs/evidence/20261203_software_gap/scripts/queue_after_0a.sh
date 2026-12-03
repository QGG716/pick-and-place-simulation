#!/bin/bash
# Runs after the 0a baseline (2026-12-03): 0b failure frames on the baseline tree, 0f batch feasibility and the
# switched-on 0a comparison on a fixed tree of AFTER_COMMIT. Waits while a field workbench UI runs. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
BASE=/home/jd/eco65-measure/20261203-381e8c2
AFTER_COMMIT=${AFTER_COMMIT:?AFTER_COMMIT required}
AFTER=/home/jd/eco65-measure/20261203-$AFTER_COMMIT
O="$MAIN/outputs/software-gap-20261203"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
CFG_AFTER=outputs/workbench/single_carton.field_obsR_software_gap_20261203.json
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
until grep -q ALL_DONE "$O/0a-base/run.log" 2>/dev/null; do sleep 60; done
echo "$(date +%T) 0a baseline done"
# the AFTER tree (same recipe as the baseline tree)
if [ ! -d "$AFTER" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$AFTER" "$AFTER_COMMIT" && cd "$AFTER" && git lfs checkout) > "$O/after-tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$AFTER/outputs/workbench/$b" ] || ln -s "$f" "$AFTER/outputs/workbench/$b"; done
  for d in install build; do [ -e "$AFTER/$d" ] || ln -s "$MAIN/$d" "$AFTER/$d"; done
  [ -e "$AFTER/assets/layout" ] || ln -s "$MAIN/assets/layout" "$AFTER/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$AFTER/outputs/eco65_native/"
fi
run_tree() {  # tree out log args...
  local tree="$1" out="$2" log="$3"; shift 3
  idle
  (cd "$tree" && M710_MOVEIT_INSTALL_PREFIX="$tree/install/moveit-dev14" PYTHONPATH="$tree/src" ECO65_TIMING=1 setsid timeout 1800 "$PY" "$@" > "$log" 2>&1)
  echo "$(date +%T) $(basename "$out") exit $?"
}
# 0b: the 2026-11-23 frames (no complete plan on site; 3 still failed in the 11-24 replay) on the baseline code
mkdir -p "$O/0b"
for t in 49c7361d b7037b72 c07b50b5 7d34bd14 cbfee7bc 564cfcde 8d733bfc 90c7aaed 8af1e4ef ede9b41e 9707b9cc; do
  out="$O/0b/$t"; [ -f "$out/replay-report.json" ] && continue
  rec=$(ls -d "$MAIN/outputs/single_carton/${t}"*/ | head -1)
  run_tree "$BASE" "$out" "$O/0b/$t.log" tools/replay_single_carton_record.py "$rec" --config "$CFG_BASE" --frozen-scene --plan-cycle-entry --prewarm-workers --start-arm-deg 60 -110 30 90 -87.3 --output "$out"
done
# 0f: batch feasibility on the 25 records, current planning and the fast tier
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
for mode in normal fast; do
  mkdir -p "$O/0f/$mode"
  for t in $TASKS; do
    out="$O/0f/$mode/$t"; [ -f "$out/batch-feasibility.json" ] && continue
    rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    extra=(); [ $mode = fast ] && extra=(--fast)
    rm -rf -- "$out"
    run_tree "$AFTER" "$out" "$O/0f/$mode/$t.log" tools/batch_feasibility.py "$rec" --config "$CFG_BASE" --output "$out" "${start[@]}" "${extra[@]}"
  done
done
# switched-on comparison of 0a (record-only audits after PLAN_READY, fast tier, ...): 3 repetitions
TREE="$AFTER" CFG="$CFG_AFTER" O="$O/0a-after" REPS=3 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$O/0a-after.log" 2>&1
echo ALL_DONE_QUEUE
