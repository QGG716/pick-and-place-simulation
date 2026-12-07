#!/bin/bash
# Round 4 queue G: the one-command machine check (task 1.3, tools/machine_equivalence_check.sh) once more, after queue F
# (ALL_DONE_R4F) and after the detach-switch k=1 queue of the session "外拉距离决策逻辑测试" (ALL_DONE_K1, or its script no
# longer running), so that its load never overlaps their timing runs. Queue E's run stopped at step 3: sourcing the ROS setup
# under set -u (AMENT_TRACE_SETUP_FILES unbound), fixed in the commit that adds this script. Fixed tree at COMMIT, dev19.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
k1_done() { grep -qs ALL_DONE_K1 "$G"/q20261207k1-*/queue.log || ! pgrep -f "queue_k1.sh" > /dev/null; }
until grep -qs ALL_DONE_R4F "$G"/q20261206r4f-*/queue.log && k1_done; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4g-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4g start $COMMIT" >> "$Q/queue.log"
PY="$MAIN/.venv-workbench/bin/python"
TREE=/home/jd/eco65-measure/20261206-$COMMIT
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
guarded() {  # guarded NAME CMD...: CMD in its own process group, killed when a field UI starts (return 99)
  local name="$1"; shift
  setsid "$@" &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then kill -TERM -- -"$pid" 2>/dev/null; sleep 2; kill -KILL -- -"$pid" 2>/dev/null
      echo "$(date +%T) killed $name: field UI started" >> "$Q/guard.log"; wait "$pid"; return 99; fi
    sleep 1
  done
  wait "$pid"
}
until [ -f "$Q/machine-check.done" ]; do idle
  (cd "$TREE" && PREFIX="$TREE/install/moveit-dev19" BUILD="$MAIN/build/moveit-dev19" PY="$PY" ROS_PY="$MAIN/.venv/bin/python" \
     MANIFEST="$MAIN/configs/workbench/machine_reference_manifest.json" REF="$MAIN/outputs/machine_reference" OUT="$Q/machine-check" \
     guarded machine timeout 10800 bash tools/machine_equivalence_check.sh > "$Q/machine-check.log" 2>&1)
  rc=$?; echo "$(date +%T) machine check exit $rc $(tail -1 "$Q/machine-check.log")" >> "$Q/queue.log"
  [ $rc -ne 99 ] && touch "$Q/machine-check.done"
done
echo ALL_DONE_R4G >> "$Q/queue.log"
