#!/bin/bash
# 2026-12-07 user request "外拉距离按失败原因决定 ... 把 k 设为 1 即可。你去测试一下，看是否有收益":
# detach_profile_switch k=1 (round 3 task 6.1 switch, offline only) on round 4 queue C's fixed tree ee0889a (src identical
# to HEAD 6e30cac), dev19, production mode, one pass each, back to back:
#   0a-base (20261207), 0a-k1, 0a-k5 (25 records x 1; paired against this queue's 0a-base)
#   0f-k1, 0f-k5 (25 frames; decisions compared with queue C's 0f-base of the same tree)
# Second version (10:5x): the first attempt (first-attempt/) lost two 0a-base records to the field-UI guard (killed and
# skipped, which changed two later plans through the pass's cross-cycle inheritance) and its 0a-k1 overlapped another
# session's replay. 0a passes now use run_0a_ordered.sh (killed records rerun in order, inheritance restored, other
# measurements waited for before every record); 0f frames killed by the UI guard are rerun.
# Before every step it waits while a field workbench UI or another measurement runs. Output q20261207k1-ee0889a.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
COMMIT=ee0889a
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$G/q20261207k1-$COMMIT"; mkdir -p "$Q"
C="$G/q20261206r4c-$COMMIT"
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"; R4="$MAIN/docs/evidence/20261206_round4/scripts"
K="$MAIN/docs/evidence/20261207_detach_switch_k1/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
PREFIX=moveit-dev19
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
others() { pgrep -af "replay_single_carton_record|batch_feasibility|perception_path_bench|e2e_fake_io_job|machine_equivalence|pytest|colcon|m710_clearance_test|check_eco65_single_carton_native" \
           | grep -v "q20261207k1" | grep -v pgrep | grep -q .; }
idle() {
  while :; do
    while ui || others; do sleep 30; done
    while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done
    ui || others || return 0
  done
}
echo "$(date +%F' '%T) queue k1 (second version) start $COMMIT (tree $TREE, $PREFIX)" >> "$Q/queue.log"
[ -e "$TREE/${V}_k1.json" ] || ln -s "$MAIN/${V}_k1.json" "$TREE/${V}_k1.json"
( while sleep 30; do  # interference log: anything else measuring while this queue runs
    if others; then echo "$(date +%T) other measurement: $(pgrep -af 'queue_r4|replay_single_carton_record|batch_feasibility|perception_path_bench|e2e_fake_io_job|pytest|colcon|m710_clearance_test|check_eco65_single_carton_native' | grep -v q20261207k1 | grep -v pgrep | cut -c1-160 | tr '\n' ';')" >> "$Q/interference.log"; fi
  done ) &
MON=$!
summaries() {
  "$PY" "$S/compare_equiv.py" "$3" "$1/$2" --output "$1/$2-vs-base.json" >> "$1/$2.log" 2>&1
  "$PY" "$S/summarize_0a.py" "$1/$2" --output "$1/$2-summary.json" > "$1/$2-summary.log" 2>&1
  "$PY" "$R/critical_path_4_1.py" "$1/$2" --output "$1/$2-critical-path.json" > "$1/$2-critical-path.log" 2>&1
}
run0a() {  # run0a NAME CFG BASE
  [ -f "$Q/$1.done" ] && return; idle
  echo "$(date +%T) $1 start" >> "$Q/queue.log"
  TREE="$TREE" PREFIX="$PREFIX" CFG="$2" O="$Q/$1" bash "$K/run_0a_ordered.sh" > "$Q/$1.log" 2>&1
  summaries "$Q" "$1" "$3"; touch "$Q/$1.done"; echo "$(date +%T) $1 done" >> "$Q/queue.log"
}
kill_out() {  # kill_out SIGNAL OUT: the session of the frame's `setsid timeout` (batch_feasibility and its native workers)
  local p; for p in $(pgrep -f -- "timeout 2400 .*batch_feasibility.py .*--output $2( |\$)"); do kill -"$1" -- -"$p" 2>/dev/null; done
}
batch() {  # batch OUT CFG TASK
  local out="$1" cfg="$2" t="$3"
  while [ ! -f "$out/batch-feasibility.json" ]; do
    local rec start=() killed=0 overlap=0; rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1)
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    idle; rm -rf -- "$out"; mkdir -p "$(dirname "$out")"
    (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 2400 "$PY" tools/batch_feasibility.py "$rec" --config "$cfg" \
       --output "$out" "${start[@]}" > "$out.log" 2>&1) &
    local pid=$!
    while kill -0 "$pid" 2>/dev/null; do
      if ui; then kill_out TERM "$out"; sleep 2; kill_out KILL "$out"; killed=1; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard.log"; fi
      others && overlap=1
      sleep 1
    done
    wait "$pid"
    if [ $killed = 1 ]; then rm -rf -- "$out"; continue; fi
    [ $overlap = 1 ] && echo "$out $(date +%T) overlapped another measurement" >> "$Q/overlap.log"
    break
  done
}
run0f() {  # run0f NAME CFG
  [ -f "$Q/$1.done" ] && return
  echo "$(date +%T) $1 start" >> "$Q/queue.log"
  for t in $TASKS; do batch "$Q/$1/$t" "$2" "$t"; done
  "$PY" "$R/compare_0f.py" "$C/0f-base" "$Q/$1" --src "$TREE/src" --output "$Q/$1-vs-base.json" >> "$Q/queue.log" 2>&1
  "$PY" "$S/summarize_0f.py" "$1=$Q/$1" --output "$Q/$1-summary.json" > "$Q/$1-summary.log" 2>&1
  touch "$Q/$1.done"; echo "$(date +%T) $1 done" >> "$Q/queue.log"
}
run0a 0a-base "$V.json" "$C/0a-base"
run0a 0a-k1 "${V}_k1.json" "$Q/0a-base"
run0a 0a-k5 "${V}_k5.json" "$Q/0a-base"
"$PY" "$R4/paired_0a.py" --queue "$Q" --baseline 0a-base --runs 0a-k1 0a-k5 --output "$Q/paired-0a.json" > "$Q/paired-0a.log" 2>&1
run0f 0f-k1 "${V}_k1.json"
run0f 0f-k5 "${V}_k5.json"
kill "$MON" 2>/dev/null
echo ALL_DONE_K1 >> "$Q/queue.log"
