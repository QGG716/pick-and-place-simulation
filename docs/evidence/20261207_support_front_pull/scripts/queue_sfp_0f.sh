#!/bin/bash
# 2026-12-07 follow-up (peer session "外拉距离决策逻辑测试", user: "两点要注意的，通知那个对话去测一下"): 0f (25 frames x 2
# cartons, tools/batch_feasibility.py) with the 20261208 variant (V3, one straight pull profile [0.06]) and, for the
# pairing, V0 (20261207_default_size, the variant V3 is derived from). Same measurement tree as the 0a replays of this
# task (TREE at 5a20697, dev19), production mode, ECO65_TIMING=1, nice 19, one pass each, V3 first.
# batch_feasibility.py reads the record's saved geometry.json / site-scene.json (frozen), where support_front_policy and
# thickness_check cannot act (first attempt, 0f-frozen-scene-first-attempt/). So each frame is first rebuilt with the
# variant by tools/replay_single_carton_record.py --scene-only (box recovery + scene from the saved RGB-D and masks, as
# the 0a replays of this task) into 0f-scene-<V>/<frame>/, and batch_feasibility runs on that folder.
# Before every frame it waits while a field workbench UI or another offline planning measurement runs; a frame killed
# because a field UI started is rerun. Other sessions' work (e.g. the dual-camera bench) is not waited for, only logged.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
TREE=/home/jd/eco65-measure/20261207-1a9d172-sfp; PREFIX=moveit-dev19
Q="$G/q20261207sfp-1a9d172"
BASE0F="$G/q20261206r4c-ee0889a/0f-base"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
cfg() { case $1 in V0) echo outputs/workbench/single_carton.field_obsR_20261207_default_size.json;;
  V3) echo outputs/workbench/single_carton.field_obsR_20261208_support_front_pull.json;; esac; }
ui_now() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
ui() { ui_now && { sleep 2; ui_now; }; }
others() { pgrep -af "replay_single_carton_record|batch_feasibility|perception_path_bench|e2e_fake_io_job|machine_equivalence|m710_clearance_test|check_eco65_single_carton_native" \
           | grep -v "q20261207sfp" | grep -v pgrep | grep -q .; }
ready() { while ui || others; do echo "$(date +%T) waiting: $(ui && echo 'field UI ')$(others && echo 'other measurement')" >> "$Q/guard-0f.log"; sleep 20; done; }
kill_out() { local p; for p in $(pgrep -f -- "timeout 2400 nice -n 19 .*batch_feasibility.py .*--output $2( |\$)"); do kill -"$1" -- -"$p" 2>/dev/null; done; }
batch() {  # batch OUT CFG TASK
  local out="$1" cfg="$2" t="$3"
  while [ ! -f "$out/batch-feasibility.json" ]; do
    local rec start=() killed=0; rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1)
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    ready; rm -rf -- "$out"; mkdir -p "$(dirname "$out")"
    local sc="${out/\/0f-V/\/0f-scene-V}"; rm -rf -- "$sc"; mkdir -p "$(dirname "$sc")"
    (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" nice -n 19 timeout 600 "$PY" tools/replay_single_carton_record.py "$rec" \
       --config "$cfg" --scene-only --output "$sc" > "$sc.log" 2>&1)
    [ -f "$sc/site-scene.json" ] || { echo "$(date +%T) scene rebuild failed $sc" >> "$Q/guard-0f.log"; return; }
    rec="$sc"
    echo "$(date +%T) start $out (load $(cut -d' ' -f1 /proc/loadavg); bench $(pgrep -f dual_camera_vision_bench >/dev/null && echo running || echo no))" >> "$Q/guard-0f.log"
    (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 2400 nice -n 19 "$PY" tools/batch_feasibility.py "$rec" --config "$cfg" \
       --output "$out" "${start[@]}" > "$out.log" 2>&1) &
    local pid=$!
    while kill -0 "$pid" 2>/dev/null; do
      if ui; then kill_out TERM "$out"; sleep 2; kill_out KILL "$out"; killed=1; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard-0f.log"; fi
      sleep 1
    done
    wait "$pid"
    if [ $killed = 1 ]; then rm -rf -- "$out"; continue; fi
    break
  done
}
run0f() {  # run0f NAME VARIANT
  [ -f "$Q/$1.done" ] && return
  echo "$(date +%T) $1 start" >> "$Q/queue-0f.log"
  for t in $TASKS; do batch "$Q/$1/$t" "$(cfg "$2")" "$t"; done
  "$PY" "$R/compare_0f.py" "$BASE0F" "$Q/$1" --src "$TREE/src" --output "$Q/$1-vs-r4c-base.json" >> "$Q/queue-0f.log" 2>&1
  "$PY" "$S/summarize_0f.py" "$1=$Q/$1" --output "$Q/$1-summary.json" > "$Q/$1-summary.log" 2>&1
  touch "$Q/$1.done"; echo "$(date +%T) $1 done" >> "$Q/queue-0f.log"
}
echo "$(date +%F' '%T) queue 0f start (tree $TREE at $(git -C "$TREE" rev-parse --short HEAD), $PREFIX)" >> "$Q/queue-0f.log"
run0f 0f-V3 V3
run0f 0f-V0 V0
"$PY" "$R/compare_0f.py" "$Q/0f-V0" "$Q/0f-V3" --src "$TREE/src" --output "$Q/0f-V3-vs-V0.json" >> "$Q/queue-0f.log" 2>&1
echo ALL_DONE_0F >> "$Q/queue-0f.log"
