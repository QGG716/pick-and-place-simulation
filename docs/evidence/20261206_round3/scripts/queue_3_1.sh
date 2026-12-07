#!/bin/bash
# Round 3 task 3.1: the merged mainline (feat/eco65-plan-process-20261205 merged) on the unified prefix install/moveit-dev18.
#  1 native checks on dev18 (m710_clearance_test optimized/reference, check_eco65_single_carton_native.py)
#  2 0a (25 records) with the merged variant 20261207, compared with the round 2 variant 0a (ec84e1d) and the dev16 baseline
#  3 0f (25 frames, batch_feasibility) with the merged variant, compared with the round 2 variant 0f (ec84e1d)
#  4 tools/check_plan_process.py on 978aac04 / 2d3fd8e5 with the merged variant (A in-process vs B planning process)
# Fixed worktree of COMMIT; field UI guard (waits / kills on UI start); every path quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206r3a-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261207.json
PFX=moveit-dev18
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
mkdir -p "$Q"; echo "$(date +%F' '%T) queue 3.1 start $COMMIT" >> "$Q/queue.log"
idle
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PFX"
# 1 native checks
O="$Q/native-checks"; mkdir -p "$O"
if [ ! -f "$O/summary.log" ]; then
  idle
  ( cd "$TREE" && source /opt/ros/humble/setup.bash
    for mode in optimized reference; do
      timeout 3600 "$MAIN/build/$PFX/m710_clearance_test" $mode > "$O/m710_clearance_test-$mode.log" 2>&1; echo "m710_clearance_test $mode exit $?" >> "$O/summary.log"
    done
    PYTHONPATH="$TREE/src" timeout 3600 "$MAIN/.venv/bin/python" tools/check_eco65_single_carton_native.py \
      --output "$O/check_eco65_single_carton_native" > "$O/check_eco65_single_carton_native.log" 2>&1
    echo "check_eco65_single_carton_native exit $?" >> "$O/summary.log" )
fi
# 2 0a
name=0a-merged
TREE="$TREE" PREFIX=$PFX CFG="$CFG" O="$Q/$name" REPS=1 "$R/run_0a_prefix.sh" > "$Q/$name.log" 2>&1
"$PY" "$S/compare_equiv.py" "$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0a-variant" "$Q/$name" --output "$Q/$name-vs-ec84e1d-variant.json" >> "$Q/$name.log" 2>&1
"$PY" "$S/compare_equiv.py" "$MAIN/outputs/software-gap-20261203/q20261206e-9ff6312/0a-baseline-dev16" "$Q/$name" --output "$Q/$name-vs-baseline-dev16.json" >> "$Q/$name.log" 2>&1
"$PY" "$S/summarize_0a.py" "$Q/$name" --output "$Q/$name-summary.json" > "$Q/$name-summary.log" 2>&1
"$PY" "$R/critical_path_4_1.py" "$Q/$name" --output "$Q/$name-critical-path.json" > "$Q/$name-critical-path.log" 2>&1
# 3 0f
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
for t in $TASKS; do batch "$Q/0f-merged/$t" "$CFG" "$t"; done
"$PY" "$R/compare_0f.py" "$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0f-variant" "$Q/0f-merged" --src "$TREE/src" --output "$Q/0f-merged-vs-ec84e1d-variant.json" >> "$Q/queue.log" 2>&1
"$PY" "$S/summarize_0f.py" merged="$Q/0f-merged" ec84e1d="$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0f-variant" \
  --output "$Q/0f-merged-summary.json" > "$Q/0f-merged-summary.log" 2>&1
# 4 check_plan_process
for t in 978aac04a2344cc2855c7a63be5f13e6 2d3fd8e58f5d47c8b4fadbcab3680615; do
  out="$Q/plan-process/${t:0:8}"; [ -f "$out/plan-process-check.json" ] && continue; rm -rf -- "$out"; mkdir -p "$(dirname "$out")"; idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" timeout 2400 "$PY" tools/check_plan_process.py "/home/jd/eco65-field/20261205-78ac99f/outputs/single_carton/$t" \
     --config "$CFG" --output "$out" --order AB > "$out.log" 2>&1); echo "$(date +%T) plan-process $t exit $?" >> "$Q/run.log"
done
echo ALL_DONE_3_1 >> "$Q/queue.log"
