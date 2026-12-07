#!/bin/bash
# Round 4 queue C (after queue B: ALL_DONE_R4B). Planning switches with unchanged results, on one fixed tree, back to back:
#   0a-base, 0a-plan (_r4_plan: candidate batching + binding_track_reuse), 0a-plan_cpu (+ cpu_affinity)   25 records x 1
#   0f-base, 0f-plan_cpu   (batch results compared with 0f-base; in-batch preplans plan through the same planner)
# Field UI guard (planning process excluded), load guard, paths quoted. Output q20261206r4c-<COMMIT>.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
until grep -qs ALL_DONE_R4B "$G"/q20261206r4b-*/queue.log; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4c-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4c start $COMMIT" >> "$Q/queue.log"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"; R4="$MAIN/docs/evidence/20261206_round4/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
PREFIX=moveit-dev19; [ -f "$MAIN/install/moveit-dev19/lib/libm710_perception.so" ] || PREFIX=moveit-dev18
TREE=/home/jd/eco65-measure/20261206-$COMMIT
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
summaries() {
  "$PY" "$S/compare_equiv.py" "$3" "$1/$2" --output "$1/$2-vs-base.json" >> "$1/$2.log" 2>&1
  "$PY" "$S/summarize_0a.py" "$1/$2" --output "$1/$2-summary.json" > "$1/$2-summary.log" 2>&1
  "$PY" "$R/critical_path_4_1.py" "$1/$2" --output "$1/$2-critical-path.json" > "$1/$2-critical-path.log" 2>&1
}
run0a() {  # run0a NAME CFG BASE
  [ -f "$Q/$1.done" ] && return; idle
  TREE="$TREE" PREFIX="$PREFIX" CFG="$2" O="$Q/$1" REPS=1 "$R/run_0a_prefix.sh" > "$Q/$1.log" 2>&1
  summaries "$Q" "$1" "$3"; touch "$Q/$1.done"; echo "$(date +%T) $1 done" >> "$Q/queue.log"
}
batch() {  # batch OUT CFG TASK
  local out="$1" cfg="$2" t="$3"
  [ -f "$out/batch-feasibility.json" ] && return
  local rec start=(); rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1)
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; mkdir -p "$(dirname "$out")"; idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 2400 "$PY" tools/batch_feasibility.py "$rec" --config "$cfg" \
     --output "$out" "${start[@]}" > "$out.log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then kill -TERM -- -"$pid" 2>/dev/null; sleep 2; kill -KILL -- -"$pid" 2>/dev/null; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard.log"; rm -rf -- "$out"; fi
    sleep 1
  done
  wait "$pid"
}
run0f() {  # run0f NAME CFG
  [ -f "$Q/$1.done" ] && return
  for t in $TASKS; do batch "$Q/$1/$t" "$2" "$t"; done
  [ "$1" != 0f-base ] && "$PY" "$R/compare_0f.py" "$Q/0f-base" "$Q/$1" --src "$TREE/src" --output "$Q/$1-vs-base.json" >> "$Q/queue.log" 2>&1
  "$PY" "$S/summarize_0f.py" "$1=$Q/$1" --output "$Q/$1-summary.json" > "$Q/$1-summary.log" 2>&1
  touch "$Q/$1.done"; echo "$(date +%T) $1 done" >> "$Q/queue.log"
}
run0a 0a-base "$V.json" "$G/q20261206r3c-e2a85f7/0a-base"
run0a 0a-plan "${V}_r4_plan.json" "$Q/0a-base"
run0a 0a-plan_cpu "${V}_r4_plan_cpu.json" "$Q/0a-base"
"$PY" "$R4/paired_0a.py" --queue "$Q" --runs 0a-plan 0a-plan_cpu --output "$Q/paired-0a.json" > "$Q/paired-0a.log" 2>&1
run0f 0f-base "$V.json"
run0f 0f-plan_cpu "${V}_r4_plan_cpu.json"
"$PY" "$R4/rejected_work_0f.py" "$Q/0f-plan_cpu" --output "$Q/rejected-work-0f-plan_cpu.json" > /dev/null 2>&1
echo ALL_DONE_R4C >> "$Q/queue.log"
