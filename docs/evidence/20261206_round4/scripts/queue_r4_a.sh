#!/bin/bash
# Round 4 queue A. Starts only after round 3's queue_4_round3.sh (ALL_DONE_ROUND3_QUEUE in q20261206r3c-*/queue.log)
# and queue_5_box.sh (ALL_DONE_QUEUE_5 in q20261206r3d-*/queue.log) are both finished (agreed with the round 3 session).
#  1 build install/moveit-dev19 (Release) from the main tree's ros2/m710_moveit_backend: dev18's sources + libm710_perception
#  2 native checks on dev19: m710_clearance_test optimized / reference, tools/check_eco65_single_carton_native.py
#  3 fixed measurement tree at COMMIT (dev19 if step 2 passed, else dev18); 0a, 25 records x 1, ECO65_TIMING=1:
#      0a-base (merged variant 20261207), 0a-cand (_r4_cand), 0a-cand_cpu (_r4_cand_cpu)      production, vs 0a-base
#      0a-det (_r4_det), 0a-s_all_det (_r4_s_all_det, ECO65_VERIFY_CANDIDATE_LOOP=1 + ECO65_VERIFY_NATIVE_KERNELS=1)   vs 0a-det
#  4 task 2.1: tools/perception_path_bench.py on the 25 0a frames x 3: variant 20261206 (the task's reference) and _r4_percep_r3
# Field UI guard (the planning process excluded), load guard, paths quoted. Output q20261206r4a-<COMMIT>.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
done3() { grep -qs ALL_DONE_ROUND3_QUEUE "$G"/q20261206r3c-*/queue.log && grep -qs ALL_DONE_QUEUE_5 "$G"/q20261206r3d-*/queue.log; }
until done3; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4a-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4a start $COMMIT" >> "$Q/queue.log"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"; R4="$MAIN/docs/evidence/20261206_round4/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
idle
# 1 build dev19
B="$MAIN/build/moveit-dev19"; I="$MAIN/install/moveit-dev19"
if [ ! -f "$Q/build.done" ]; then
  ( source /opt/ros/humble/setup.bash
    cmake -S "$MAIN/ros2/m710_moveit_backend" -B "$B" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$I" &&
    cmake --build "$B" -j 8 && cmake --install "$B" ) > "$Q/build.log" 2>&1
  echo "build exit $?" >> "$Q/queue.log"; [ -f "$I/lib/libm710_perception.so" ] && touch "$Q/build.done"
fi
# 2 native checks on dev19
O="$Q/native-checks-dev19"; mkdir -p "$O"
if [ -f "$Q/build.done" ] && [ ! -f "$O/summary.log" ]; then
  idle
  ( cd "$MAIN" && source /opt/ros/humble/setup.bash && export M710_MOVEIT_INSTALL_PREFIX="$I"
    for mode in optimized reference; do
      timeout 3600 "$B/m710_clearance_test" $mode > "$O/m710_clearance_test-$mode.log" 2>&1; echo "m710_clearance_test $mode exit $?" >> "$O/summary.log"
    done
    PYTHONPATH="$MAIN/src" timeout 3600 "$MAIN/.venv/bin/python" tools/check_eco65_single_carton_native.py \
      --output "$O/check_eco65_single_carton_native" > "$O/check_eco65_single_carton_native.log" 2>&1
    echo "check_eco65_single_carton_native exit $?" >> "$O/summary.log" )
  cat "$O/summary.log" >> "$Q/queue.log"
fi
PREFIX=moveit-dev18
[ -f "$O/summary.log" ] && [ "$(grep -c 'exit 0' "$O/summary.log")" = 3 ] && PREFIX=moveit-dev19
echo "$(date +%T) measurement prefix $PREFIX" >> "$Q/queue.log"
# 3 fixed tree
TREE=/home/jd/eco65-measure/20261206-$COMMIT
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
summaries() {  # summaries DIR NAME BASE
  "$PY" "$S/compare_equiv.py" "$3" "$1/$2" --output "$1/$2-vs-base.json" >> "$1/$2.log" 2>&1
  "$PY" "$S/summarize_0a.py" "$1/$2" --output "$1/$2-summary.json" > "$1/$2-summary.log" 2>&1
  "$PY" "$R/critical_path_4_1.py" "$1/$2" --output "$1/$2-critical-path.json" > "$1/$2-critical-path.log" 2>&1
}
run0a() {  # run0a NAME CFG BASE [env...]
  local name="$1" cfg="$2" base="$3"; shift 3
  [ -f "$Q/$name.done" ] && return
  idle
  env "$@" TREE="$TREE" PREFIX="$PREFIX" CFG="$cfg" O="$Q/$name" REPS=1 "$R/run_0a_prefix.sh" > "$Q/$name.log" 2>&1
  summaries "$Q" "$name" "$base"
  touch "$Q/$name.done"; echo "$(date +%T) $name done" >> "$Q/queue.log"
}
run0a 0a-base "$V.json" "$G/q20261206r3c-e2a85f7/0a-base"
run0a 0a-cand "${V}_r4_cand.json" "$Q/0a-base"
run0a 0a-cand_cpu "${V}_r4_cand_cpu.json" "$Q/0a-base"
run0a 0a-det "${V}_r4_det.json" "$Q/0a-base"
run0a 0a-s_all_det "${V}_r4_s_all_det.json" "$Q/0a-det" ECO65_VERIFY_CANDIDATE_LOOP=1 ECO65_VERIFY_NATIVE_KERNELS=1
"$PY" "$R4/paired_0a.py" --queue "$Q" --runs 0a-cand 0a-cand_cpu --output "$Q/paired-0a.json" > "$Q/paired-0a.log" 2>&1
"$PY" "$R4/rejected_work_0a.py" "$Q/0a-base" --output "$Q/rejected-work-0a-base.json" > "$Q/rejected-work-0a-base.log" 2>&1
# 4 task 2.1
RECS=""
for t in $TASKS; do rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); [ -z "$rec" ] && rec=$(ls -d "$OLD/${t}"*/ | head -1); RECS="$RECS $rec"; done
for spec in "percep-20261206 outputs/workbench/single_carton.field_obsR_software_gap_20261206.json" "percep-r3 ${V}_r4_percep_r3.json"; do
  set -- $spec; [ -f "$Q/$1.json" ] && continue; idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 3600 \
     "$PY" tools/perception_path_bench.py $RECS --config "$2" --repeat 3 --output "$Q/$1.json" > "$Q/$1.log" 2>&1)
  echo "$(date +%T) $1 exit $?" >> "$Q/queue.log"
done
echo ALL_DONE_R4A >> "$Q/queue.log"
