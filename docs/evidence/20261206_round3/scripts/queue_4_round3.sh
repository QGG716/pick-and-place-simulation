#!/bin/bash
# Round 3 timing queue (after queue_3_1 / queue_3_2 and the other session's queue_unseen.sh):
#  a  0a-merged: the record 420ff275 killed at 15:54 (a --check-config matched the UI guard), on the 3.1 tree, + summaries
#  b  0a-base (merged variant 20261207, slices off) on this tree: the baseline of 4.1 / 4.2 / 6.1, back to back with them
#  c  4.2: 0a-cpu (cpu_affinity P_LANES_E_AUDITS)
#  d  4.1: 0a-s_all-verify (all three slices, ECO65_VERIFY_CANDIDATE_LOOP=1 + ECO65_VERIFY_NATIVE_KERNELS=1, D9 tolerances),
#          0a-s_all, 0a-s_seg, 0a-s_dt, 0a-s_rp (production timing), 0f-s_all (batch result vs Python)
#  e  6.1: 0a-k3, 0a-k5, 0f-k3, 0f-k5 (report only), 0f-base
# Every 0a / 0f compared with 0a-base / 0f-base; prefix install/moveit-dev18; field UI guard; paths quoted.
MAIN="/home/jd/下载/code/eco65 pick and place"
ui() { pgrep -f "python (-u )?-m unloading_sim.workbench" >/dev/null; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
others() { pgrep -f "queue_3_[0-9a-z_]*\.sh" >/dev/null || pgrep -f "queue_unseen\.sh" >/dev/null; }
while others; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
TREE=/home/jd/eco65-measure/20261206-$COMMIT
Q="$MAIN/outputs/software-gap-20261203/q20261206r3c-$COMMIT"
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
V=outputs/workbench/single_carton.field_obsR_software_gap_20261207
mkdir -p "$Q"; echo "$(date +%F' '%T) queue round3 start $COMMIT" >> "$Q/queue.log"
idle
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
run0a() {  # run0a NAME CFG [env...]
  local name="$1" cfg="$2"; shift 2
  [ -f "$Q/$name.done" ] && return
  env "$@" TREE="$TREE" PREFIX=moveit-dev18 CFG="$cfg" O="$Q/$name" REPS=1 "$R/run_0a_prefix.sh" > "$Q/$name.log" 2>&1
  [ "$name" != 0a-base ] && summaries "$Q" "$name" "$Q/0a-base"
  [ "$name" = 0a-base ] && summaries "$Q" "$name" "$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0a-variant"
  touch "$Q/$name.done"; echo "$(date +%T) $name done" >> "$Q/queue.log"
}
batch() {  # batch OUT CFG TASK
  local out="$1" cfg="$2" t="$3"; shift 3
  [ -f "$out/batch-feasibility.json" ] && return
  local rec start=(); rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1)
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; mkdir -p "$(dirname "$out")"; idle
  (cd "$TREE" && M710_MOVEIT_INSTALL_PREFIX="$TREE/install/moveit-dev18" PYTHONPATH="$TREE/src" ECO65_TIMING=1 setsid timeout 2400 "$PY" tools/batch_feasibility.py "$rec" --config "$cfg" \
     --output "$out" "${start[@]}" "$@" > "$out.log" 2>&1) &
  local pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then kill -TERM -- -"$pid" 2>/dev/null; sleep 2; kill -KILL -- -"$pid" 2>/dev/null; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard.log"; rm -rf -- "$out"; fi
    sleep 1
  done
  wait "$pid"
}
run0f() {  # run0f NAME CFG
  [ -f "$Q/$1.done" ] && return
  for t in $TASKS; do batch "$Q/$1/$t" "$2" "$t"; done
  [ "$1" != 0f-base ] && "$PY" "$R/compare_0f.py" "$Q/0f-base" "$Q/$1" --src "$TREE/src" --output "$Q/$1-vs-base.json" >> "$Q/queue.log" 2>&1
  "$PY" "$S/summarize_0f.py" "$1=$Q/$1" --output "$Q/$1-summary.json" > "$Q/$1-summary.log" 2>&1
  touch "$Q/$1.done"; echo "$(date +%T) $1 done" >> "$Q/queue.log"
}
# a
A="$MAIN/outputs/software-gap-20261203/q20261206r3a-93e5b9c"
if [ ! -f "$A/0a-merged/rep1/420ff275/replay-report.json" ]; then
  TASKS=420ff275 TREE=/home/jd/eco65-measure/20261206-93e5b9c PREFIX=moveit-dev18 CFG="$V.json" O="$A/0a-merged" REPS=1 "$R/run_0a_prefix.sh" >> "$A/0a-merged.log" 2>&1
  "$PY" "$S/compare_equiv.py" "$MAIN/outputs/software-gap-20261203/q20261205r2-ec84e1d/0a-variant" "$A/0a-merged" --output "$A/0a-merged-vs-ec84e1d-variant.json" >> "$A/0a-merged.log" 2>&1
  "$PY" "$S/summarize_0a.py" "$A/0a-merged" --output "$A/0a-merged-summary.json" > "$A/0a-merged-summary.log" 2>&1
  "$PY" "$R/critical_path_4_1.py" "$A/0a-merged" --output "$A/0a-merged-critical-path.json" > "$A/0a-merged-critical-path.log" 2>&1
  echo "$(date +%T) a 420ff275 rerun done" >> "$Q/queue.log"
fi
# b, c
run0a 0a-base "$V.json"
run0a 0a-cpu "${V}_cpu.json"
# d
run0a 0a-s_all-verify "${V}_s_all.json" ECO65_VERIFY_CANDIDATE_LOOP=1 ECO65_VERIFY_NATIVE_KERNELS=1
run0a 0a-s_all "${V}_s_all.json"
run0a 0a-s_seg "${V}_s_seg.json"
run0a 0a-s_dt "${V}_s_dt.json"
run0a 0a-s_rp "${V}_s_rp.json"
run0f 0f-base "$V.json"
run0f 0f-s_all "${V}_s_all.json"
# e
run0a 0a-k3 "${V}_k3.json"
run0a 0a-k5 "${V}_k5.json"
run0f 0f-k3 "${V}_k3.json"
run0f 0f-k5 "${V}_k5.json"
echo ALL_DONE_ROUND3_QUEUE >> "$Q/queue.log"
