#!/bin/bash
# Round 2 section 4 step 1 slices SEGMENT + DETACH_TRANSFER queue (install/moveit-dev17) on a fixed tree of the main tree HEAD. Field UI guard as before.
#  1 (native checks ran before the commit: 4_1_step1/native-checks-dev17-detach-transfer)
#  2 0a baseline: variant 20261206 on dev17 (switch off; includes the plan_detach_transfer split) vs 0a-variant of ec84e1d - expect 25/25
#  3 0a SEGMENT+DETACH_TRANSFER verify: ECO65_VERIFY_CANDIDATE_LOOP=1
#  4 0a SEGMENT+DETACH_TRANSFER production: plans vs ec84e1d and vs the dev17 baseline, timing
#  5 directed pytest
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
idle
COMMIT=$(cd "$MAIN" && git rev-parse --short HEAD)
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206f-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
REF="$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0a-variant"
CFG_V=outputs/workbench/single_carton.field_obsR_software_gap_20261206.json
CFG_SEG=outputs/workbench/single_carton.field_obsR_software_gap_20261206_seg_dt.json
mkdir -p "$Q"; echo "$(date +%F' '%T) queue f start $COMMIT" >> "$Q/queue.log"
if [ ! -d "$TREE" ]; then
  (cd "$MAIN" && GIT_LFS_SKIP_SMUDGE=1 git worktree add --detach "$TREE" "$COMMIT" && cd "$TREE" && git lfs checkout) > "$Q/tree.log" 2>&1
  for f in "$MAIN"/outputs/workbench/*; do b=$(basename "$f"); [ -e "$TREE/outputs/workbench/$b" ] || ln -s "$f" "$TREE/outputs/workbench/$b"; done
  for d in install build; do [ -e "$TREE/$d" ] || ln -s "$MAIN/$d" "$TREE/$d"; done
  [ -e "$TREE/assets/layout" ] || ln -s "$MAIN/assets/layout" "$TREE/assets/layout"
  cp -an "$MAIN/outputs/eco65_native/." "$TREE/outputs/eco65_native/"
fi
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev17"
run() {  # run NAME CFG [env...]
  local name="$1" cfg="$2"; shift 2
  env "$@" TREE="$TREE" PREFIX=moveit-dev17 CFG="$cfg" O="$Q/$name" REPS=1 "$R/run_0a_prefix.sh" > "$Q/$name.log" 2>&1
  "$PY" "$S/compare_equiv.py" "$REF" "$Q/$name" --output "$Q/$name-vs-ec84e1d-variant.json" >> "$Q/$name.log" 2>&1
  "$PY" "$S/summarize_0a.py" "$Q/$name" --output "$Q/$name-summary.json" > "$Q/$name-summary.log" 2>&1
  "$PY" "$R/critical_path_4_1.py" "$Q/$name" --output "$Q/$name-critical-path.json" > "$Q/$name-critical-path.log" 2>&1
}
run 0a-baseline-dev17 "$CFG_V"
run 0a-segdt-verify "$CFG_SEG" ECO65_VERIFY_CANDIDATE_LOOP=1
run 0a-segdt "$CFG_SEG"
"$PY" "$S/compare_equiv.py" "$Q/0a-baseline-dev17" "$Q/0a-segdt" --output "$Q/0a-segdt-vs-baseline-dev17.json" >> "$Q/queue.log" 2>&1
guarded() {  # guarded LOG cmd... (killed if a field UI starts)
  local log="$1"; shift; idle
  (cd "$TREE" && setsid "$@" > "$log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then pkill -KILL -s "$(ps -o sid= -p "$pid" | tr -d ' ')" 2>/dev/null; echo "$(date +%T) killed $log: field UI started" >> "$Q/guard.log"; fi
    sleep 1
  done
  wait "$pid"; echo "$(date +%T) $log exit $?" >> "$Q/run.log"
}
cd "$TREE"
files=$(ls tests/ | grep -E "\.py$" | grep -E "single_carton|continuous|site|2026120|2026113|2026112" | grep -v test_layout_single_carton | sed 's|^|tests/|')
ui_files=$(grep -l "tk.Tk()\|import tkinter" $files)
rest=$(for f in $files; do echo "$ui_files" | grep -qx "$f" || echo "$f"; done)
guarded "$Q/pytest-non-ui.log" env ECO65_TEST_KERNELS_PREFIX="$TREE/install/moveit-dev17" timeout 7200 "$PY" -m pytest -q -p no:cacheprovider $rest
for f in $ui_files; do guarded "$Q/pytest-ui-$(basename "$f" .py).log" timeout 1800 "$PY" -m pytest -q -p no:cacheprovider "$f"; done
echo ALL_DONE_ROUND2F >> "$Q/queue.log"
