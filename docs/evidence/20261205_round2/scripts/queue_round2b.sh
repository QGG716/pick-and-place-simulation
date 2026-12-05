#!/bin/bash
# Round 2 second queue: after the first (ALL_DONE_ROUND2 in FIRST_Q/queue.log), on a fixed tree of the main tree HEAD:
#  3.2 box recovery serial vs 4 children, bit for bit, 25 field frames; 2.4 pseudo batch with the pool hand-back wait;
#  3.5 0f with the release region warm start vs the d427299 0f; 3.4 0a twice in deterministic mode, compared with each
#  other and with the production r2same run; native checks; directed pytest. Field UI guard as in queue_round2.sh.
MAIN="/home/jd/下载/code/eco65 pick and place"
FIRST_Q=${FIRST_Q:?FIRST_Q required}
until grep -q ALL_DONE_ROUND2 "$FIRST_Q/queue.log" 2>/dev/null; do sleep 60; done
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
idle
COMMIT=$(cd "$MAIN" && git rev-parse --short HEAD)
TREE=/home/jd/eco65-measure/20261205-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261205r2b-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
CFG_SAME=outputs/workbench/single_carton.field_obsR_software_gap_20261205_kernels3_r2same.json
CFG_DET=outputs/workbench/single_carton.field_obsR_software_gap_20261205_kernels3_r2same_det.json
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
mkdir -p "$Q"; echo "$(date +%F' '%T) queue b start $COMMIT" >> "$Q/queue.log"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev14"
guarded() {  # guarded LOG cmd... (killed if a field UI starts)
  local log="$1"; shift; idle
  (cd "$TREE" && setsid "$@" > "$log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then pkill -KILL -s "$(ps -o sid= -p "$pid" | tr -d ' ')" 2>/dev/null; echo "$(date +%T) killed $log: field UI started" >> "$Q/guard.log"; fi
    sleep 1
  done
  wait "$pid"; echo "$(date +%T) $log exit $?" >> "$Q/run.log"
}
rec() { local r; r=$(ls -d "$NEW/${1}"*/ 2>/dev/null | head -1); [ -z "$r" ] && r=$(ls -d "$OLD/${1}"*/ | head -1); echo "$r"; }
start() { [ -n "$(ls -d "$NEW/${1}"*/ 2>/dev/null | head -1)" ] || echo "--start-arm-deg 60 -110 30 90 -87.3"; }
# 3.2
records=(); for t in $TASKS; do records+=("$(rec "$t")"); done
guarded "$Q/3_2-box-recovery.log" env PYTHONPATH="$TREE/src" timeout 3600 "$PY" "$R/check_box_recovery.py" --config "$CFG_BASE" --processes 4 \
  --output "$Q/3_2-box-recovery.json" "${records[@]}"
# 2.4 with the hand-back wait
for mode in DEDICATED_PROCESS PLANNING_POOL; do for t in 16729295 351f1175 c3752a7c; do
  out="$Q/2_4-handback/$mode/$t"; [ -f "$out/batch-feasibility.json" ] && continue; mkdir -p "$(dirname "$out")"
  guarded "$out.log" env PYTHONPATH="$TREE/src" ECO65_TIMING=1 timeout 2400 "$PY" tools/batch_feasibility.py "$(rec $t)" --config "$CFG_SAME" \
    --output "$out" $(start $t) --overlap --record-worker "$mode" --repeat-last 2 --pool-handback
done; done
"$PY" "$R/summarize_2_4.py" "$Q/2_4-handback" --output "$Q/2_4-handback-summary.json" >> "$Q/queue.log" 2>&1
# 3.5 warm start
for t in $TASKS; do out="$Q/0f-warm/$t"; [ -f "$out/batch-feasibility.json" ] && continue; mkdir -p "$Q/0f-warm"
  guarded "$out.log" env PYTHONPATH="$TREE/src" ECO65_TIMING=1 timeout 1800 "$PY" tools/batch_feasibility.py "$(rec $t)" --config "$CFG_BASE" \
    --output "$out" $(start $t) --detach-end-precheck --job-cache --warm-start
done
"$PY" "$R/compare_0f.py" "$MAIN/outputs/software-gap-20261203/q20261205-d427299/0f" "$Q/0f-warm" --src "$TREE/src" --output "$Q/0f-warm-vs-d427299.json" >> "$Q/queue.log" 2>&1
# 3.4 deterministic 0a twice
for k in 1 2; do
  TREE="$TREE" CFG="$CFG_DET" O="$Q/0a-det-$k" REPS=1 "$S/run_0a.sh" > "$Q/0a-det-$k.log" 2>&1
done
"$PY" "$S/compare_equiv.py" "$Q/0a-det-1" "$Q/0a-det-2" --output "$Q/0a-det-1-vs-2.json" >> "$Q/queue.log" 2>&1
"$PY" "$S/compare_equiv.py" "$FIRST_Q/0a-r2same" "$Q/0a-det-1" --output "$Q/0a-det-vs-r2same.json" >> "$Q/queue.log" 2>&1
"$PY" "$S/summarize_0a.py" "$Q/0a-det-1" --output "$Q/0a-det-1-summary.json" >> "$Q/queue.log" 2>&1
# native checks and directed pytest
O="$Q/native-checks"; mkdir -p "$O"
guarded "$O/m710_clearance_test-optimized.log" bash -c "source /opt/ros/humble/setup.bash && timeout 3600 '$MAIN/build/moveit-dev14/m710_clearance_test' optimized"
guarded "$O/m710_clearance_test-reference.log" bash -c "source /opt/ros/humble/setup.bash && timeout 3600 '$MAIN/build/moveit-dev14/m710_clearance_test' reference"
guarded "$O/check_eco65_single_carton_native.log" bash -c "source /opt/ros/humble/setup.bash && PYTHONPATH='$TREE/src' timeout 3600 '$MAIN/.venv/bin/python' tools/check_eco65_single_carton_native.py --output '$O/check_eco65_single_carton_native'"
cd "$TREE"
files=$(ls tests/ | grep -E "\.py$" | grep -E "single_carton|continuous|site|2026120|2026113|2026112" | grep -v test_layout_single_carton | sed 's|^|tests/|')
ui_files=$(grep -l "tk.Tk()\|import tkinter" $files)
rest=$(for f in $files; do echo "$ui_files" | grep -qx "$f" || echo "$f"; done)
guarded "$Q/pytest-non-ui.log" timeout 7200 "$PY" -m pytest -q -p no:cacheprovider $rest
for f in $ui_files; do guarded "$Q/pytest-ui-$(basename "$f" .py).log" timeout 1800 "$PY" -m pytest -q -p no:cacheprovider "$f"; done
echo ALL_DONE_ROUND2B >> "$Q/queue.log"
