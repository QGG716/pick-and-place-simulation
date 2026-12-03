#!/bin/bash
# 0a (2026-12-03): planning time by span. 25 saved records (22 of 12-01 + 3 of 12-02), current field variant
# (merged detach+transfer), frozen scene, production plan_cycle entry, prewarmed resident workers, ECO65_TIMING=1,
# REPS repetitions. No device, nothing executable. Stops at once (kills the replay) if a field workbench UI starts.
cd "/home/jd/下载/code/eco65 pick and place"
export M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev14" PYTHONPATH=src ECO65_TIMING=1
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
O=${O:-outputs/software-gap-20261203/0a}
REPS=${REPS:-5}
TASKS=${TASKS:-"0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"}
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
mkdir -p $O
for r in $(seq 1 $REPS); do
  for t in $TASKS; do
    out=$O/rep$r/$t; [ -f $out/replay-report.json ] && continue
    while ui; do echo "$(date +%T) field UI running - waiting" >> $O/guard.log; sleep 60; done
    while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done
    rm -rf $out; mkdir -p $O/rep$r
    rec=$(ls -d $NEW/${t}*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d $OLD/${t}*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    setsid timeout 900 .venv-workbench/bin/python tools/replay_single_carton_record.py $rec --config $CFG --frozen-scene --plan-cycle-entry --prewarm-workers "${start[@]}" --output $out > $O/rep$r/$t.log 2>&1 &
    pid=$!
    while kill -0 $pid 2>/dev/null; do
      if ui; then kill -TERM -- -$pid; sleep 2; kill -KILL -- -$pid 2>/dev/null; echo "$(date +%T) killed $r/$t: field UI started" >> $O/guard.log; rm -rf $out; fi
      sleep 1
    done
    wait $pid; echo "rep$r $t exit $?"
  done
done
echo ALL_DONE
