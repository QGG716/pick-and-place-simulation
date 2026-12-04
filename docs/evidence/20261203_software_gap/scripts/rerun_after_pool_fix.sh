#!/bin/bash
# 2026-12-04: after the fast time-box worker fix (AFTER_COMMIT), 0f fast and the switched-on 0a again on a fixed tree.
# Same recipe as queue_after_0a.sh. Waits while a field workbench UI runs. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
AFTER_COMMIT=${AFTER_COMMIT:?AFTER_COMMIT required}
AFTER=/home/jd/eco65-measure/20261204-$AFTER_COMMIT
O="$MAIN/outputs/software-gap-20261203/rerun-$AFTER_COMMIT"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
CFG_AFTER=outputs/workbench/single_carton.field_obsR_software_gap_20261203.json
mkdir -p "$O"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
if [ ! -d "$AFTER" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$AFTER" "$AFTER_COMMIT" && cd "$AFTER" && git lfs checkout) > "$O/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$AFTER/outputs/workbench/$b" ] || ln -s "$f" "$AFTER/outputs/workbench/$b"; done
  for d in install build; do [ -e "$AFTER/$d" ] || ln -s "$MAIN/$d" "$AFTER/$d"; done
  [ -e "$AFTER/assets/layout" ] || ln -s "$MAIN/assets/layout" "$AFTER/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$AFTER/outputs/eco65_native/"
fi
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
mkdir -p "$O/0f-fast"
for t in $TASKS; do
  out="$O/0f-fast/$t"; [ -f "$out/batch-feasibility.json" ] && continue
  rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; idle
  (cd "$AFTER" && M710_MOVEIT_INSTALL_PREFIX="$AFTER/install/moveit-dev14" PYTHONPATH="$AFTER/src" ECO65_TIMING=1 setsid timeout 1800 \
     "$PY" tools/batch_feasibility.py "$rec" --config "$CFG_BASE" --output "$out" "${start[@]}" --fast > "$O/0f-fast/$t.log" 2>&1)
  echo "$(date +%T) 0f-fast $t exit $?"
done
TREE="$AFTER" CFG="$CFG_AFTER" O="$O/0a-after" REPS=3 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$O/0a-after.log" 2>&1
echo ALL_DONE_RERUN
