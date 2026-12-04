#!/bin/bash
# 2026-12-04, after rerun-80f135f: on a fixed tree of COMMIT (support clip, 5f, 5d):
#  A 0f with --detach-end-precheck --job-cache and ECO65_VERIFY_JOB_CACHE=1 (every cache hit recomputed and compared;
#    support clip effect on the second carton; not for timing)
#  C 0a with the unchanged 12-02 field variant, 1 repetition (all new switches off: equivalence with the 0a baseline)
#  B 0f with --detach-end-precheck --job-cache (timing)
#  D 0a with the 12-04 variant (12-03 switches + 5f + 5d + 4c), 1 repetition
# Same tree recipe as queue_after_0a.sh. Waits while a field workbench UI runs. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}
TREE=/home/jd/eco65-measure/20261204-$COMMIT
O="$MAIN/outputs/software-gap-20261203/q20261204-$COMMIT"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
CFG_NEW=outputs/workbench/single_carton.field_obsR_software_gap_20261204.json
mkdir -p "$O"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
until grep -q ALL_DONE_RERUN "$MAIN/outputs/software-gap-20261203/rerun-80f135f/queue.log" 2>/dev/null; do sleep 60; done
echo "$(date +%T) rerun-80f135f done"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$O/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
run_0f() {  # name verify
  local name="$1" verify="$2"; mkdir -p "$O/$name"
  for t in $TASKS; do
    out="$O/$name/$t"; [ -f "$out/batch-feasibility.json" ] && continue
    rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    rm -rf -- "$out"; idle
    (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev14" PYTHONPATH="$TREE/src" ECO65_TIMING=1 ECO65_VERIFY_JOB_CACHE="$verify" \
       setsid timeout 1800 "$PY" tools/batch_feasibility.py "$rec" --config "$CFG_BASE" --output "$out" "${start[@]}" \
       --detach-end-precheck --job-cache > "$O/$name/$t.log" 2>&1)
    echo "$(date +%T) $name $t exit $?"
  done
}
run_0f 0f-verify 1
TREE="$TREE" CFG="$CFG_BASE" O="$O/0a-equiv" REPS=1 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$O/0a-equiv.log" 2>&1
echo "$(date +%T) 0a-equiv done"
run_0f 0f 0
TREE="$TREE" CFG="$CFG_NEW" O="$O/0a-new" REPS=1 "$MAIN/docs/evidence/20261203_software_gap/scripts/run_0a.sh" > "$O/0a-new.log" 2>&1
echo ALL_DONE_Q20261204
