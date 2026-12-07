#!/bin/bash
# Round 4 queue E (after queue D: ALL_DONE_R4D), on a fixed tree at COMMIT (HEAD when it starts), dev19:
#  1 task 2.1: _r4_percep_nat (4 children) again, 25 0a frames x 3, now with the observe.reconstruct.* sub-spans (ee0889a)
#    that split queue A/B's 0.23-0.27 s pool overhead
#  2 task 1.3: the one-command machine check (tools/machine_equivalence_check.sh) against the reference saved by queue B
#    (queue B's run stopped at step 1: the worktree had no virtual environment; fixed in 72e8cf8)
# Field UI guard: waits while a field workbench UI runs and kills a running step (process group) when one starts.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
until grep -qs ALL_DONE_R4D "$G"/q20261206r4d-*/queue.log; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4e-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4e start $COMMIT" >> "$Q/queue.log"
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
guarded() {  # guarded NAME CMD...: run CMD in its own process group, killed if a field UI starts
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
RECS=""
for t in $TASKS; do rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); [ -z "$rec" ] && rec=$(ls -d "$OLD/${t}"*/ | head -1); RECS="$RECS $rec"; done
# 1
until [ -f "$Q/percep-nat-spans.json" ]; do idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev19" PYTHONPATH="$TREE/src" ECO65_TIMING=1 \
     guarded percep timeout 3600 "$PY" tools/perception_path_bench.py $RECS --config "${V}_r4_percep_nat.json" --repeat 3 \
     --output "$Q/percep-nat-spans.json" > "$Q/percep-nat-spans.log" 2>&1)
  rc=$?; echo "$(date +%T) percep-nat-spans exit $rc" >> "$Q/queue.log"; [ $rc -ne 99 ] && break
done
# 2
until [ -f "$Q/machine-check.done" ]; do idle
  (cd "$TREE" && PREFIX="$TREE/install/moveit-dev19" BUILD="$MAIN/build/moveit-dev19" PY="$PY" ROS_PY="$MAIN/.venv/bin/python" \
     MANIFEST="$MAIN/configs/workbench/machine_reference_manifest.json" REF="$MAIN/outputs/machine_reference" OUT="$Q/machine-check" \
     guarded machine timeout 10800 bash tools/machine_equivalence_check.sh > "$Q/machine-check.log" 2>&1)
  rc=$?; echo "$(date +%T) machine check exit $rc $(tail -1 "$Q/machine-check.log")" >> "$Q/queue.log"
  [ $rc -ne 99 ] && touch "$Q/machine-check.done"
done
echo ALL_DONE_R4E >> "$Q/queue.log"
