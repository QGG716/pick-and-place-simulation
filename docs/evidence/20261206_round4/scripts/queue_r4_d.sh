#!/bin/bash
# Round 4 queue D (after queue C: ALL_DONE_R4C): task 2.1 box recovery child count on the full perception stack
# (_r4_percep_nat with box_recovery_processes 6 and 8; 4 is queue B's percep-nat), 25 0a frames x 3, dev19.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
until grep -qs ALL_DONE_R4C "$G"/q20261206r4c-*/queue.log; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4d-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4d start $COMMIT" >> "$Q/queue.log"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
TREE=/home/jd/eco65-measure/20261206-$COMMIT
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
RECS=""
for t in $TASKS; do rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); [ -z "$rec" ] && rec=$(ls -d "$OLD/${t}"*/ | head -1); RECS="$RECS $rec"; done
for spec in "percep-nat-p6 ${V}_r4_percep_nat_p6.json" "percep-nat-p8 ${V}_r4_percep_nat_p8.json"; do
  set -- $spec; [ -f "$Q/$1.json" ] && continue; idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev19" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 3600 \
     "$PY" tools/perception_path_bench.py $RECS --config "$2" --repeat 3 --output "$Q/$1.json" > "$Q/$1.log" 2>&1)
  echo "$(date +%T) $1 exit $?" >> "$Q/queue.log"
done
echo ALL_DONE_R4D >> "$Q/queue.log"
