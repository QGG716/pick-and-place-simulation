#!/bin/bash
# Round 3 5.2-5.5 timing on a quiet machine (after queue_3_*, the other session's queue_unseen.sh and queue_4_round3.sh):
#  box recovery per frame on the 54 field frames, 4 children, 3 repetitions: serial / pickle / shared memory,
#  without options (the round 2 baseline) and with early reject + vectorized inward_bound; scene build PYTHON vs
#  PYTHON_VECTORIZED (identity + time). Fixed tree of COMMIT; field UI guard; paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 2 ]; do sleep 10; done; }
others() { pgrep -f "queue_3_[0-9a-z_]*\.sh" >/dev/null || pgrep -f "queue_unseen\.sh" >/dev/null || pgrep -f "queue_4_round3\.sh" >/dev/null; }
while others; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206r3d-$COMMIT"
PY="$MAIN/.venv-workbench/bin/python"; SC="$MAIN/docs/evidence/20261206_round3/scripts"
CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261207.json
mkdir -p "$Q"; echo "$(date +%F' '%T) queue 5 start $COMMIT" >> "$Q/queue.log"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
RECS=$(cat "$MAIN/docs/evidence/20261206_round3/5_2_early_reject/records.txt")
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev18" PYTHONPATH="$TREE/src"
idle; (cd "$TREE" && "$PY" "$SC/check_box_transport.py" --config "$CFG" --processes 4 --repeat 3 --output "$Q/transport-base.json" $RECS > "$Q/transport-base.log" 2>&1)
idle; (cd "$TREE" && "$PY" "$SC/check_box_transport.py" --config "$CFG" --processes 4 --repeat 3 --options early,vec --output "$Q/transport-early-vec.json" $RECS > "$Q/transport-early-vec.log" 2>&1)
idle; (cd "$TREE" && "$PY" "$SC/check_scene_r3.py" --config "$CFG" --repeat 3 --output "$Q/scene.json" $RECS > "$Q/scene.log" 2>&1)
echo ALL_DONE_QUEUE_5 >> "$Q/queue.log"
