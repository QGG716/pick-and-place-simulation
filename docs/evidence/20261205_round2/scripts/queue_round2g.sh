#!/bin/bash
# Round 2 section 4 step 1: all three lane slices (SEGMENT, DETACH_TRANSFER, REGION_POINT) on install/moveit-dev18,
# production 0a only (each slice was verified segment by segment in its own run / smoke). Starts after queue f.
# Plans vs ec84e1d 0a-variant and vs queue f's dev17 baseline; timing. Field UI guard as before.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
idle
COMMIT=$(cd "$MAIN" && git rev-parse --short HEAD)
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206g-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
REF="$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0a-variant"
BASE=$(ls -d "$MAIN"/outputs/software-gap-20261203/q20261206f-*/0a-baseline-dev17 2>/dev/null | head -1)
CFG=outputs/workbench/single_carton.field_obsR_software_gap_20261206_seg_dt_rp.json
mkdir -p "$Q"; echo "$(date +%F' '%T) queue g start $COMMIT" >> "$Q/queue.log"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev18"
name=0a-segdtrp
TREE="$TREE" PREFIX=moveit-dev18 CFG="$CFG" O="$Q/$name" REPS=1 "$R/run_0a_prefix.sh" > "$Q/$name.log" 2>&1
"$PY" "$S/compare_equiv.py" "$REF" "$Q/$name" --output "$Q/$name-vs-ec84e1d-variant.json" >> "$Q/$name.log" 2>&1
[ -n "$BASE" ] && "$PY" "$S/compare_equiv.py" "$BASE" "$Q/$name" --output "$Q/$name-vs-baseline-dev17.json" >> "$Q/queue.log" 2>&1
"$PY" "$S/summarize_0a.py" "$Q/$name" --output "$Q/$name-summary.json" > "$Q/$name-summary.log" 2>&1
"$PY" "$R/critical_path_4_1.py" "$Q/$name" --output "$Q/$name-critical-path.json" > "$Q/$name-critical-path.log" 2>&1
echo ALL_DONE_ROUND2G >> "$Q/queue.log"
