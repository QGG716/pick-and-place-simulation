#!/bin/bash
# Round 2 third queue (2.4 recheck after 917351e): pseudo batches of 5 plans (head, carton 2, carton 2 x3) with the pool
# hand-back wait, both record-worker modes, on a fixed tree of the main tree HEAD. Field UI guard as in queue_round2.sh.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
idle
COMMIT=$(cd "$MAIN" && git rev-parse --short HEAD)
TREE=/home/jd/eco65-measure/20261205-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261205r2c-$COMMIT"
R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_SAME=outputs/workbench/single_carton.field_obsR_software_gap_20261205_kernels3_r2same.json
mkdir -p "$Q"; echo "$(date +%F' '%T) queue c start $COMMIT" >> "$Q/queue.log"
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
for mode in DEDICATED_PROCESS PLANNING_POOL; do for t in 16729295 351f1175 c3752a7c; do
  out="$Q/2_4-handback/$mode/$t"; [ -f "$out/batch-feasibility.json" ] && continue; mkdir -p "$(dirname "$out")"
  guarded "$out.log" env PYTHONPATH="$TREE/src" ECO65_TIMING=1 timeout 2400 "$PY" tools/batch_feasibility.py "$(rec $t)" --config "$CFG_SAME" \
    --output "$out" $(start $t) --overlap --record-worker "$mode" --repeat-last 3 --pool-handback
done; done
"$PY" "$R/summarize_2_4.py" "$Q/2_4-handback" --output "$Q/2_4-handback-summary.json" >> "$Q/queue.log" 2>&1
echo ALL_DONE_ROUND2C >> "$Q/queue.log"
