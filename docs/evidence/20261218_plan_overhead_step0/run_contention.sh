#!/bin/bash
# Step 0 item 4: record-only audits vs the next carton's preplan, offline on 6264ddda (field job ccd5557e round 2:
# 6264ddda then the next carton of the batch). tools/batch_feasibility.py --overlap starts carton 2 at carton 1's
# PLAN_READY without waiting for its cleanup (as the job promotes a preplan); --record-in-plan-process runs carton 1's
# record-only audits in this process on the dedicated record worker (the field planning process does; offline they
# otherwise end PLAN_PROCESS_NOT_AVAILABLE at once = "audits off"); --gil-probe records the process CPU and how late
# a 1 ms sleeper thread wakes. Order on, off, off, on. Same scene folder as the other step-0 replays.
W="/home/jd/下载/code/eco65 pick and place/outputs/plan-overhead-20261218"; PY="$W/.venv-workbench/bin/python"
OUT=/home/jd/eco65-measure/20261218-plan-overhead; P=${CONTENTION_PREFIX:-moveit-dev25}
CFG="$W/outputs/workbench/single_carton.field_obsR_20261218_merged_gemini335l.calib-20261216-144109-5bf5f7.json"
export ROS_DOMAIN_ID=61
source "$W/docs/evidence/20261218_plan_overhead_step0/timing_lock.sh"; timing_lock_acquire $$
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
for run in on-1 off-1 off-2 on-2; do
  out="$OUT/contention/$run"; [ -f "$out/batch-feasibility.json" ] && continue
  while ui; do sleep 30; done
  rm -rf -- "$out"; mkdir -p "$(dirname "$out")"
  extra=(--overlap --gil-probe); [ "${run%-*}" = on ] && extra+=(--record-in-plan-process)
  echo "$(date +%T) contention $run start load=$(cut -d' ' -f1-3 /proc/loadavg)" >> "$OUT/queue.log"
  (cd "$W" && M710_MOVEIT_INSTALL_PREFIX="$W/install/$P" PYTHONPATH="$W/src" ECO65_TIMING=1 setsid timeout 2400 nice -n 10 "$PY" tools/batch_feasibility.py \
     "$OUT/scene/6264ddda" --config "$CFG" --output "$out" --max-cartons 3 "${extra[@]}" > "$out.log" 2>&1)
  echo "$(date +%T) contention $run done rc=$? load=$(cut -d' ' -f1-3 /proc/loadavg)" >> "$OUT/queue.log"
  uptime >> "$out.uptime"
done
timing_lock_release
echo "$(date +%T) contention ALL DONE" >> "$OUT/queue.log"
