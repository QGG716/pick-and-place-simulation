#!/bin/bash
# Round 4 queue B. Starts after queue A (ALL_DONE_R4A in q20261206r4a-*/queue.log); needs the native commit (libm710_perception
# Python side) in COMMIT and install/moveit-dev19 built by queue A.
#  1 task 2.2: check_box_recovery_r4.py on the 54 field frames with the dev19 library (byte identity, serial timing x3)
#  2 task 2.3: check_scene_r4.py on the 54 field frames (PYTHON / PYTHON_VECTORIZED / PYTHON_FAST, byte identity, x2)
#  3 task 2.1: perception path on the 25 0a frames x 3: _r4_percep_fast (round 3 switches + scene PYTHON_FAST) and
#    _r4_percep_nat (+ box_recovery_implementation NATIVE_LIBRARY)
#  4 task 1.3: machine reference from queue A's deterministic 0a (5 records) -> outputs/machine_reference + the manifest
#    configs/workbench/machine_reference_manifest.json, then the full one-command machine check on this machine
#  5 task 3.6: 0g - tools/sender_stall_bench.py --modes AFTER --load 0 for 300 s while a production 0a of _r4_cand_cpu runs
# Field UI guard (planning process excluded), load guard, paths quoted. Output q20261206r4b-<COMMIT>.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
# ... and only once the native perception commit is in HEAD (made after queue A's native checks on dev19 passed)
until grep -qs ALL_DONE_R4A "$G"/q20261206r4a-*/queue.log && (cd "$MAIN" && git cat-file -e HEAD:src/unloading_sim/workbench/single_carton/perception_native.py 2>/dev/null); do sleep 60; done
A=$(ls -d "$G"/q20261206r4a-* | head -1)
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4b-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4b start $COMMIT (queue A $A)" >> "$Q/queue.log"
R="$MAIN/docs/evidence/20261205_round2/scripts"; R4="$MAIN/docs/evidence/20261206_round4/scripts"; S="$MAIN/docs/evidence/20261203_software_gap/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
PREFIX=moveit-dev19
TREE=/home/jd/eco65-measure/20261206-$COMMIT
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX"
RECS54=$(cat "$MAIN/docs/evidence/20261206_round3/5_2_early_reject/records.txt")
# 1, 2
if [ ! -f "$Q/box54.json" ]; then idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" timeout 7200 "$PY" "$TREE/docs/evidence/20261206_round4/scripts/check_box_recovery_r4.py" \
     --config outputs/workbench/single_carton.field_obsR_software_gap_20261206.json --repeat 3 --output "$Q/box54.json" $RECS54 > "$Q/box54.log" 2>&1)
  echo "$(date +%T) box54 exit $?" >> "$Q/queue.log"; fi
if [ ! -f "$Q/scene54.json" ]; then idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" timeout 7200 "$PY" "$TREE/docs/evidence/20261206_round4/scripts/check_scene_r4.py" \
     --config "$V.json" --repeat 2 --output "$Q/scene54.json" $RECS54 > "$Q/scene54.log" 2>&1)
  echo "$(date +%T) scene54 exit $?" >> "$Q/queue.log"; fi
# 3
RECS=""
for t in $TASKS; do rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); [ -z "$rec" ] && rec=$(ls -d "$OLD/${t}"*/ | head -1); RECS="$RECS $rec"; done
for spec in "percep-fast ${V}_r4_percep_fast.json" "percep-nat ${V}_r4_percep_nat.json"; do
  set -- $spec; [ -f "$Q/$1.json" ] && continue; idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 3600 "$PY" tools/perception_path_bench.py $RECS --config "$2" --repeat 3 \
     --output "$Q/$1.json" > "$Q/$1.log" 2>&1)
  echo "$(date +%T) $1 exit $?" >> "$Q/queue.log"
done
# 4
if [ ! -f "$Q/machine-check.done" ]; then idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" "$PY" tools/machine_equivalence_check.py save-reference --run "$A/0a-det" \
     --records 16729295 ca7aee32 3d6ec7b8 a4fd78b6 0289b141 --dest "$MAIN/outputs/machine_reference" \
     --manifest "$MAIN/configs/workbench/machine_reference_manifest.json" \
     --config docs/evidence/20261206_round4/variants/single_carton.field_obsR_software_gap_20261207_r4_det.json \
     --prefix "install/$PREFIX" --commit "$COMMIT" > "$Q/save-reference.log" 2>&1)
  echo "$(date +%T) save-reference exit $?" >> "$Q/queue.log"
  (cd "$TREE" && PREFIX="$TREE/install/$PREFIX" BUILD="$MAIN/build/$PREFIX" MANIFEST="$MAIN/configs/workbench/machine_reference_manifest.json" \
     REF="$MAIN/outputs/machine_reference" OUT="$Q/machine-check" timeout 10800 bash tools/machine_equivalence_check.sh > "$Q/machine-check.log" 2>&1)
  echo "$(date +%T) machine check exit $? $(tail -1 "$Q/machine-check.log")" >> "$Q/queue.log"; touch "$Q/machine-check.done"
fi
# 5 0g under planning load
if [ ! -f "$Q/0g.json" ]; then idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" "$PY" tools/sender_stall_bench.py --modes AFTER --load 0 --seconds 300 --output "$Q/0g.json" > "$Q/0g.log" 2>&1) &
  g=$!
  sleep 5
  TREE="$TREE" PREFIX="$PREFIX" CFG="${V}_r4_cand_cpu.json" O="$Q/0a-0g-load" REPS=1 TASKS="ca7aee32 a4fd78b6 f2482243 21610fb9 bf0ab8b6 16729295 0289b141 3d6ec7b8 ee697260 4503c9b9" \
    timeout 1800 "$R/run_0a_prefix.sh" > "$Q/0a-0g-load.log" 2>&1
  wait "$g"; echo "$(date +%T) 0g exit $?" >> "$Q/queue.log"
fi
echo ALL_DONE_R4B >> "$Q/queue.log"
