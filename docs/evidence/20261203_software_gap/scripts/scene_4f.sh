#!/bin/bash
# 4f (2026-12-04): time of the scene construction after the masks (boxes, self filter, scene, registered layout)
# on the saved records: replay --scene-only with the saved masks, no frozen scene, no planning, 3 repetitions,
# on the fixed tree of COMMIT, after queue_20261204.sh. Waits while a field workbench UI runs. Paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
COMMIT=${COMMIT:?COMMIT required}
TREE=/home/jd/eco65-measure/20261204-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261204-$COMMIT"
O="$Q/4f-scene"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
CFG_BASE=outputs/workbench/single_carton.field_step_layout_v2_calib20261130_obsR_20261202.json
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
until grep -q ALL_DONE_Q20261204 "$Q/queue.log" 2>/dev/null; do sleep 60; done
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
for r in 1 2 3; do
  mkdir -p "$O/rep$r"
  for t in $TASKS; do
    out="$O/rep$r/$t"; [ -f "$out/replay-report.json" ] && continue
    rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); [ -z "$rec" ] && rec=$(ls -d "$OLD/${t}"*/ | head -1)
    rm -rf -- "$out"; idle
    (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev14" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 900 \
       "$PY" tools/replay_single_carton_record.py "$rec" --config "$CFG_BASE" --scene-only --output "$out" > "$O/rep$r/$t.log" 2>&1)
    echo "$(date +%T) rep$r $t exit $?"
  done
done
echo ALL_DONE_4F
