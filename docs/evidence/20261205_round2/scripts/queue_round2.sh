#!/bin/bash
# Round 2 (task 2026-12-05) measurement queue on a fixed tree of COMMIT. Every heavy step waits while a field
# workbench UI runs (and run_0a.sh kills its replay if one starts); load < 3 before each run. Paths quoted.
#  1 native checks (m710_clearance_test optimized/reference, check_eco65_single_carton_native) - dev14 prefix
#  2 2.4: pseudo batch (head + carton 2 + carton 2 x2) with --overlap, record worker PLANNING_POOL vs DEDICATED_PROCESS
#  3 2.7: 0f with the 12-02 configuration + detach_outward_rise (same options as the d427299 0f), compared with it
#  4 2.10: 0f and 0a (25 records) with the round 2 variant; 0a compared with 0a-kernels3 (e7a7e38)
#  5 directed pytest in the tree
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required (LATEST: the main tree HEAD when the field UI has closed)}
ui0() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
if [ "$COMMIT" = LATEST ]; then
  while ui0; do sleep 60; done
  COMMIT=$(cd "$MAIN" && git rev-parse --short HEAD)
fi
TREE=/home/jd/eco65-measure/20261205-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261205r2-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"
R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
CFG_RISE=outputs/workbench/single_carton.field_obsR_20261202_rise_20261205.json
CFG_K3=outputs/workbench/single_carton.field_obsR_software_gap_20261205_kernels3.json
CFG_V=outputs/workbench/single_carton.field_obsR_software_gap_20261206.json
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
mkdir -p "$Q"; echo "$(date +%F' '%T) queue start $COMMIT" >> "$Q/queue.log"
idle
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev14"
# 1 native checks
O="$Q/native-checks"; mkdir -p "$O"
if [ ! -f "$O/summary.log" ]; then
  idle
  ( cd "$TREE" && source /opt/ros/humble/setup.bash
    for mode in optimized reference; do
      timeout 3600 "$MAIN/build/moveit-dev14/m710_clearance_test" $mode > "$O/m710_clearance_test-$mode.log" 2>&1; echo "m710_clearance_test $mode exit $?" >> "$O/summary.log"
    done
    PYTHONPATH="$TREE/src" timeout 3600 "$MAIN/.venv/bin/python" tools/check_eco65_single_carton_native.py \
      --output "$O/check_eco65_single_carton_native" > "$O/check_eco65_single_carton_native.log" 2>&1
    echo "check_eco65_single_carton_native exit $?" >> "$O/summary.log" )
fi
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
    if ui; then pkill -TERM -f "batch_feasibility.py $rec" ; sleep 2; pkill -KILL -f "batch_feasibility.py $rec"; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard.log"; rm -rf -- "$out"; fi
    sleep 1
  done
  wait "$pid"; echo "$(date +%T) $out exit $?" >> "$Q/run.log"
}
# 2 record-only audits on their own process (2.4), pseudo batches of 4 plans
for mode in PLANNING_POOL DEDICATED_PROCESS; do
  for t in 16729295 351f1175 c3752a7c; do
    batch "$Q/2_4/$mode/$t" "$CFG_K3" "$t" --overlap --record-worker "$mode" --repeat-last 2
  done
done
"$PY" "$R/summarize_2_4.py" "$Q/2_4" --output "$Q/2_4-summary.json" >> "$Q/queue.log" 2>&1
# 3 outward rise along the near-vertical edge (2.7) vs the d427299 0f
for t in $TASKS; do batch "$Q/0f-rise/$t" "$CFG_RISE" "$t" --detach-end-precheck --job-cache; done
"$PY" "$R/compare_0f.py" "$MAIN/outputs/software-gap-20261203/q20261205-d427299/0f" "$Q/0f-rise" --src "$TREE/src" \
  --output "$Q/0f-rise-vs-d427299.json" >> "$Q/queue.log" 2>&1
# 4a result-identical round 2 switches only (3.1 digest, 3.3 screen order, 2.4 record worker): 0a vs 0a-kernels3, expect 25/25
CFG_SAME=outputs/workbench/single_carton.field_obsR_software_gap_20261205_kernels3_r2same.json
TREE="$TREE" CFG="$CFG_SAME" O="$Q/0a-r2same" REPS=1 "$S/run_0a.sh" > "$Q/0a-r2same.log" 2>&1
"$PY" "$S/compare_equiv.py" "$MAIN/outputs/software-gap-20261203/q20261205-e7a7e38/0a-kernels3" "$Q/0a-r2same" \
  --output "$Q/0a-r2same-vs-kernels3.json" >> "$Q/0a-r2same.log" 2>&1
"$PY" "$S/summarize_0a.py" "$Q/0a-r2same" --output "$Q/0a-r2same-summary.json" > "$Q/0a-r2same-summary.log" 2>&1
"$PY" "$R/report_3_1.py" "$Q/0a-r2same" --output "$Q/report-3_1-0a-r2same.json" >> "$Q/report-3_1.log" 2>&1
"$PY" "$R/report_3_3.py" "$Q/0a-r2same" --output "$Q/report-3_3-0a-r2same.json" >> "$Q/report-3_3.log" 2>&1
# 4 the round 2 variant (2.10): 0f and 0a
for t in $TASKS; do batch "$Q/0f-variant/$t" "$CFG_V" "$t"; done
"$PY" "$S/summarize_0f.py" variant="$Q/0f-variant" d427299="$MAIN/outputs/software-gap-20261203/q20261205-d427299/0f" \
  --output "$Q/0f-variant-summary.json" > "$Q/0f-variant-summary.log" 2>&1
TREE="$TREE" CFG="$CFG_V" O="$Q/0a-variant" REPS=1 "$S/run_0a.sh" > "$Q/0a-variant.log" 2>&1
"$PY" "$S/compare_equiv.py" "$MAIN/outputs/software-gap-20261203/q20261205-e7a7e38/0a-kernels3" "$Q/0a-variant" \
  --output "$Q/0a-variant-vs-kernels3.json" >> "$Q/0a-variant.log" 2>&1
"$PY" "$S/summarize_0a.py" "$Q/0a-variant" --output "$Q/0a-variant-summary.json" > "$Q/0a-variant-summary.log" 2>&1
"$PY" "$R/report_3_1.py" "$Q/0a-variant" --output "$Q/report-3_1-0a-variant.json" > "$Q/report-3_1.log" 2>&1
[ -f "$R/report_3_3.py" ] && "$PY" "$R/report_3_3.py" "$Q/0a-variant" --output "$Q/report-3_3-0a-variant.json" > "$Q/report-3_3.log" 2>&1
# 5 directed pytest (killed if a field UI starts: planner tests start native workers)
guarded() {  # guarded LOG cmd...
  local log="$1"; shift; idle
  (cd "$TREE" && setsid "$@" > "$log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then pkill -KILL -s "$(ps -o sid= -p "$pid" | tr -d ' ')" 2>/dev/null; echo "$(date +%T) killed pytest: field UI started" >> "$Q/guard.log"; fi
    sleep 1
  done
  wait "$pid"; echo "$log exit $?" >> "$Q/pytest-directed.log"
}
cd "$TREE"
files=$(ls tests/ | grep -E "\.py$" | grep -E "single_carton|continuous|site|2026120|2026113|2026112" | grep -v test_layout_single_carton | sed 's|^|tests/|')
ui_files=$(grep -l "tk.Tk()\|import tkinter" $files)
rest=$(for f in $files; do echo "$ui_files" | grep -qx "$f" || echo "$f"; done)
guarded "$Q/pytest-non-ui.log" timeout 7200 "$PY" -m pytest -q -p no:cacheprovider $rest
for f in $ui_files; do guarded "$Q/pytest-ui-$(basename "$f" .py).log" timeout 1800 "$PY" -m pytest -q -p no:cacheprovider "$f"; done
echo ALL_DONE_ROUND2 >> "$Q/queue.log"
