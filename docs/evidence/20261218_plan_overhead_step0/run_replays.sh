#!/bin/bash
# 2026-12-18 plan overhead: offline replays of the step-0 frame set on this branch (tree = this worktree).
# usage: run_replays.sh LABEL CONFIG PREFIX [--reverse] FRAME...
#   LABEL  output folder name (e.g. base-det, base-n1); CONFIG a file in outputs/workbench; PREFIX e.g. moveit-dev25
# Scene: rebuilt once per frame with --scene-only (shared by every label: the A switches do not touch geometry),
# then tools/batch_feasibility.py --max-cartons 3 with ECO65_TIMING=1 (per-carton timing-events.json).
# Own ROS domain 61 (field 42); waits while a field workbench UI runs and kills a running replay when one starts.
W="/home/jd/下载/code/eco65 pick and place/outputs/plan-overhead-20261218"; PY="$W/.venv-workbench/bin/python"
OUT=/home/jd/eco65-measure/20261218-plan-overhead; mkdir -p "$OUT"
LABEL=$1 CFG=$2 PREFIX=$3; shift 3
REV=0; [ "$1" = --reverse ] && { REV=1; shift; }
FRAMES=("$@"); [ $REV = 1 ] && FRAMES=($(printf '%s\n' "$@" | tac))
export ROS_DOMAIN_ID=61
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
SCENE_CFG="$W/outputs/workbench/single_carton.field_obsR_20261218_merged_gemini335l.calib-20261216-144109-5bf5f7.json"
record() { find /home/jd/eco65-field -maxdepth 4 -type d -name "$1*" -path '*single_carton*' | head -1; }
for t in "${FRAMES[@]}"; do
  rec=$(record $t); sc="$OUT/scene/$t"; out="$OUT/$LABEL/$t"
  [ -f "$out/batch-feasibility.json" ] && continue
  while ui; do sleep 30; done
  if [ ! -f "$sc/site-scene.json" ]; then
    rm -rf -- "$sc"; mkdir -p "$OUT/scene"
    (cd "$W" && M710_MOVEIT_INSTALL_PREFIX="$W/install/$PREFIX" PYTHONPATH="$W/src" nice -n 10 timeout 900 "$PY" tools/replay_single_carton_record.py "$rec" \
       --config "$SCENE_CFG" --scene-only --output "$sc" > "$sc.log" 2>&1)
    [ -f "$sc/site-scene.json" ] || { echo "$(date +%T) $LABEL $t scene failed" >> "$OUT/queue.log"; continue; }
  fi
  rm -rf -- "$out"; mkdir -p "$(dirname "$out")"
  echo "$(date +%T) $LABEL $t start load=$(cut -d' ' -f1-3 /proc/loadavg)" >> "$OUT/queue.log"
  (cd "$W" && M710_MOVEIT_INSTALL_PREFIX="$W/install/$PREFIX" PYTHONPATH="$W/src" ECO65_TIMING=1 setsid timeout 2400 nice -n 10 "$PY" tools/batch_feasibility.py "$sc" \
     --config "$W/outputs/workbench/$CFG" --output "$out" --max-cartons 3 > "$out.log" 2>&1) &
  pid=$!
  while kill -0 $pid 2>/dev/null; do
    if ui; then pkill -TERM -f -- "--output $out" ; sleep 3; pkill -KILL -f -- "--output $out"; echo "$(date +%T) $LABEL $t killed (field UI)" >> "$OUT/queue.log"; fi
    sleep 2
  done
  wait $pid; echo "$(date +%T) $LABEL $t done rc=$? load=$(cut -d' ' -f1-3 /proc/loadavg)" >> "$OUT/queue.log"
  uptime >> "$out.uptime"
done
echo "$(date +%T) $LABEL ALL DONE" >> "$OUT/queue.log"
