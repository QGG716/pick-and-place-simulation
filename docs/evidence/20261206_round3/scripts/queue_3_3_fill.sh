#!/bin/bash
# Round 3 3.1: the two 0f frames of q20261206r3a-93e5b9c killed by the UI guard at 16:32 / 16:44 (my e2e smoke runs started
# a planning process, `python -m unloading_sim.workbench.single_carton.plan_process`, which matched the guard). Runs after
# queue 3.2 on the 3.1 tree, then the 0f comparison and summary again. Named queue_3_* on purpose: the other session's
# queue waits for every queue_3_* script.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
while pgrep -f "queue_3_2\.sh" >/dev/null; do sleep 30; done
A="$MAIN/outputs/software-gap-20261203/q20261206r3a-93e5b9c"; TREE=/home/jd/eco65-measure/20261206-93e5b9c
R="$MAIN/docs/evidence/20261205_round2/scripts"; S="$MAIN/docs/evidence/20261203_software_gap/scripts"; PY="$MAIN/.venv-workbench/bin/python"
CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261207.json
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton; OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
for t in 351f1175 8e3bee4a; do
  out="$A/0f-merged/$t"; [ -f "$out/batch-feasibility.json" ] && continue
  rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev18" PYTHONPATH="$TREE/src" ECO65_TIMING=1 timeout 2400 "$PY" tools/batch_feasibility.py "$rec" \
     --config "$CFG" --output "$out" "${start[@]}" > "$out.log" 2>&1); echo "$(date +%T) $out exit $?" >> "$A/run.log"
done
"$PY" "$R/compare_0f.py" "$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0f-variant" "$A/0f-merged" --src "$TREE/src" --output "$A/0f-merged-vs-ec84e1d-variant.json" >> "$A/queue.log" 2>&1
"$PY" "$S/summarize_0f.py" merged="$A/0f-merged" ec84e1d="$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0f-variant" --output "$A/0f-merged-summary.json" > "$A/0f-merged-summary.log" 2>&1
echo ALL_DONE_3_3_FILL >> "$A/queue.log"
