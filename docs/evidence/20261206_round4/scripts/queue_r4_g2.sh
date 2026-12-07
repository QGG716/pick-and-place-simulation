#!/bin/bash
# Round 4 queue G2 (2026-12-07): queue G (6324be2) failed 2 of 5 records by 1.2e-7 / 2.3e-6 rad only through IK seeds
# inherited from other records (cross-cycle inheritance; the reference came out of queue A's 25-record pass, the check
# ran 5 records into one folder). With the fixed check (each record alone) this queue first saves an isolated reference
# (SAVE_REFERENCE; the previous reference plans kept in outputs/machine_reference-queueA-9bbbbce, its manifest in the
# queue folder), then runs the whole check against it. Fixed tree at COMMIT, dev19, same field UI guard as queue G.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261207r4g2-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4g2 start $COMMIT" >> "$Q/queue.log"
PY="$MAIN/.venv-workbench/bin/python"
TREE=/home/jd/eco65-measure/20261207-$COMMIT-g2
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
BACK="$MAIN/outputs/machine_reference-queueA-9bbbbce"
[ -d "$BACK" ] || cp -a "$MAIN/outputs/machine_reference" "$BACK"
[ -f "$Q/manifest-queueA-9bbbbce.json" ] || cp "$MAIN/configs/workbench/machine_reference_manifest.json" "$Q/manifest-queueA-9bbbbce.json"
run() {  # run NAME [ENV=VALUE...]: the check in the tree (refuses itself while a field UI runs)
  local name="$1"; shift; idle
  (cd "$TREE" && env "$@" PREFIX="$TREE/install/moveit-dev19" BUILD="$MAIN/build/moveit-dev19" PY="$PY" ROS_PY="$MAIN/.venv/bin/python" \
     MANIFEST="$MAIN/configs/workbench/machine_reference_manifest.json" REF="$MAIN/outputs/machine_reference" OUT="$Q/$name" \
     timeout 10800 bash tools/machine_equivalence_check.sh > "$Q/$name.log" 2>&1)
  local rc=$?; echo "$(date +%T) $name exit $rc $(tail -1 "$Q/$name.log")" >> "$Q/queue.log"; return $rc
}
run save-reference SAVE_REFERENCE="$COMMIT" && run machine-check
echo ALL_DONE_R4G2 >> "$Q/queue.log"
