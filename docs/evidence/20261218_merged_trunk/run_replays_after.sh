#!/bin/bash
# 2026-12-18 merged trunk (eec482e) before/after: per field frame, scene rebuilt by the variant, then batch_feasibility (<=3 cartons).
# BEFORE = tree 20261217-86fb39c (old trunk) + fast_cycle Gemini config, dev21; AFTER = merge worktree + merged variant, dev24.
# Stops a running replay (and retries later) while a field workbench UI runs.
MAIN="/home/jd/下载/code/eco65 pick and place"; PY="$MAIN/.venv-workbench/bin/python"
OUT=/tmp/claude-1000/s/616975490115/scratchpad/replay; mkdir -p "$OUT"
BEFORE_TREE=/home/jd/eco65-field/20261217-86fb39c; BEFORE_PREFIX=moveit-dev21
BEFORE_CFG="$BEFORE_TREE/outputs/workbench/single_carton.field_obsR_20261216_fast_cycle_gemini335l.calib-20261216-144109-5bf5f7.json"
AFTER_TREE=/home/jd/eco65-measure/20261218-eec482e; AFTER_PREFIX=moveit-dev24
AFTER_CFG=/home/jd/eco65-measure/20261218-eec482e/outputs/workbench/single_carton.field_obsR_20261218_merged_gemini335l.calib-20261216-144109-5bf5f7.json
export ROS_DOMAIN_ID=48
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
run() {  # run LABEL TREE PREFIX CFG REC
  local label=$1 tree=$2 prefix=$3 cfg=$4 rec=$5 t; t=$(basename "$rec" | cut -c1-8)
  local sc="$OUT/scene-$label/$t" out="$OUT/$label/$t"
  [ -f "$out/batch-feasibility.json" ] && return
  while ui; do sleep 30; done
  rm -rf -- "$sc" "$out"; mkdir -p "$(dirname "$sc")" "$(dirname "$out")"
  (cd "$tree" && M710_MOVEIT_INSTALL_PREFIX="$tree/install/$prefix" PYTHONPATH="$tree/src" nice -n 10 timeout 900 "$PY" tools/replay_single_carton_record.py "$rec" \
     --config "$cfg" --scene-only --output "$sc" > "$sc.log" 2>&1)
  [ -f "$sc/site-scene.json" ] || { echo "$(date +%T) $label $t scene failed" >> "$OUT/queue-after.log"; return; }
  echo "$(date +%T) $label $t start" >> "$OUT/queue-after.log"
  (cd "$tree" && M710_MOVEIT_INSTALL_PREFIX="$tree/install/$prefix" PYTHONPATH="$tree/src" ECO65_TIMING=1 setsid timeout 2400 nice -n 10 "$PY" tools/batch_feasibility.py "$sc" \
     --config "$cfg" --output "$out" --max-cartons 3 > "$out.log" 2>&1) &
  local pid=$!
  while kill -0 $pid 2>/dev/null; do
    if ui; then pkill -TERM -f -- "--output $out" ; sleep 3; pkill -KILL -f -- "--output $out"; echo "$(date +%T) $label $t killed (field UI)" >> "$OUT/queue-after.log"; fi
    sleep 2
  done
  wait $pid; echo "$(date +%T) $label $t done rc=$?" >> "$OUT/queue-after.log"
}
for rec in "$@"; do
  run after "$AFTER_TREE" $AFTER_PREFIX "$AFTER_CFG" "$rec"
  : run before "$BEFORE_TREE" $BEFORE_PREFIX "$BEFORE_CFG" "$rec"
done
echo "$(date +%T) ALL DONE" >> "$OUT/queue-after.log"
