#!/bin/bash
# Round 4 queue F (after queue E: ALL_DONE_R4E, and only once the dated variant single_carton.field_obsR_software_gap_20261208.json
# exists in outputs/workbench): the variant itself on one fixed tree, dev19.
#  1 task 2.1 perception path, 25 0a frames x 3
#  2 0a, 25 records x 1, compared with queue C's 0a-base (20261207) and paired (paired_0a.py)
#  3 0f, 25 records, compared with queue C's 0f-base
#  4 end-to-end fake-IO batch job (tools/e2e_fake_io_job.py, field record 978aac04, 6 cartons, motion scale 1) for round 3's
#    field candidate _ui_sweep and for 20261208, compared with round 3's compare_e2e.py
# Field UI guard: waits while a field workbench UI runs and kills a running step (its process group) when one starts.
MAIN="/home/jd/下载/code/eco65 pick and place"
G="$MAIN/outputs/software-gap-20261203"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
idle() { while ui; do sleep 60; done; while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done; }
V8=outputs/workbench/single_carton.field_obsR_software_gap_20261208.json
until grep -qs ALL_DONE_R4E "$G"/q20261206r4e-*/queue.log && [ -f "$MAIN/$V8" ]; do sleep 60; done
COMMIT=${COMMIT:-$(cd "$MAIN" && git rev-parse --short HEAD)}
Q="$G/q20261206r4f-$COMMIT"; mkdir -p "$Q"; echo "$(date +%F' '%T) queue r4f start $COMMIT" >> "$Q/queue.log"
C=$(ls -d "$G"/q20261206r4c-* | head -1)
S="$MAIN/docs/evidence/20261203_software_gap/scripts"; R="$MAIN/docs/evidence/20261205_round2/scripts"; R4="$MAIN/docs/evidence/20261206_round4/scripts"
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
REC=/home/jd/eco65-field/20261205-78ac99f/outputs/single_carton/978aac04a2344cc2855c7a63be5f13e6
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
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
RECS=""
for t in $TASKS; do rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); [ -z "$rec" ] && rec=$(ls -d "$OLD/${t}"*/ | head -1); RECS="$RECS $rec"; done
# 1 perception path
until [ -f "$Q/percep-20261208.json" ]; do idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" ECO65_TIMING=1 guarded percep timeout 3600 "$PY" tools/perception_path_bench.py $RECS \
     --config "$V8" --repeat 3 --output "$Q/percep-20261208.json" > "$Q/percep-20261208.log" 2>&1)
  rc=$?; echo "$(date +%T) percep-20261208 exit $rc" >> "$Q/queue.log"; [ $rc -ne 99 ] && break
done
# 2 0a (run_0a_prefix.sh has its own UI guard)
if [ ! -f "$Q/0a-20261208.done" ]; then idle
  TREE="$TREE" PREFIX="$PREFIX" CFG="$V8" O="$Q/0a-20261208" REPS=1 "$R/run_0a_prefix.sh" > "$Q/0a-20261208.log" 2>&1
  "$PY" "$S/compare_equiv.py" "$C/0a-base" "$Q/0a-20261208" --output "$Q/0a-20261208-vs-base.json" >> "$Q/0a-20261208.log" 2>&1
  "$PY" "$S/summarize_0a.py" "$Q/0a-20261208" --output "$Q/0a-20261208-summary.json" > "$Q/0a-20261208-summary.log" 2>&1
  "$PY" "$R/critical_path_4_1.py" "$Q/0a-20261208" --output "$Q/0a-20261208-critical-path.json" > "$Q/0a-20261208-critical-path.log" 2>&1
  ln -sfn "$C/0a-base" "$Q/0a-base"; ln -sfn "$C/0a-base-summary.json" "$Q/0a-base-summary.json"; ln -sfn "$C/0a-base-critical-path.json" "$Q/0a-base-critical-path.json"
  "$PY" "$R4/paired_0a.py" --queue "$Q" --runs 0a-20261208 --output "$Q/paired-0a.json" > "$Q/paired-0a.log" 2>&1
  touch "$Q/0a-20261208.done"; echo "$(date +%T) 0a-20261208 done" >> "$Q/queue.log"
fi
# 3 0f
batch() {  # batch OUT TASK
  local out="$1" t="$2"; [ -f "$out/batch-feasibility.json" ] && return 0
  local rec start=(); rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1)
  [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
  rm -rf -- "$out"; mkdir -p "$(dirname "$out")"; idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" ECO65_TIMING=1 guarded "0f $t" timeout 2400 "$PY" tools/batch_feasibility.py "$rec" --config "$V8" \
     --output "$out" "${start[@]}" > "$out.log" 2>&1)
}
if [ ! -f "$Q/0f-20261208.done" ]; then
  for t in $TASKS; do until batch "$Q/0f-20261208/$t" "$t"; [ $? -ne 99 ]; do :; done; done
  "$PY" "$R/compare_0f.py" "$C/0f-base" "$Q/0f-20261208" --src "$TREE/src" --output "$Q/0f-20261208-vs-base.json" >> "$Q/queue.log" 2>&1
  "$PY" "$S/summarize_0f.py" "0f-20261208=$Q/0f-20261208" --output "$Q/0f-20261208-summary.json" > "$Q/0f-20261208-summary.log" 2>&1
  touch "$Q/0f-20261208.done"; echo "$(date +%T) 0f-20261208 done" >> "$Q/queue.log"
fi
# 4 end-to-end fake IO
e2e() {  # e2e LABEL CFG
  local out="$Q/e2e-$1"; [ -f "$out/e2e-report.json" ] && return 0; rm -rf -- "$out"; idle
  (cd "$TREE" && PYTHONPATH="$TREE/src" guarded "e2e $1" timeout 3000 "$PY" tools/e2e_fake_io_job.py "$REC" --config "$2" --output "$out" \
     --cartons 6 --motion-scale 1 --label "$1" > "$out.log" 2>&1)
  local rc=$?; echo "$(date +%T) e2e-$1 exit $rc" >> "$Q/queue.log"
  # native workers of this tree that outlived the job (by PID; the pattern names this tree's own prefix only)
  for p in $(pgrep -f "$TREE/install/$PREFIX/lib/m710_moveit_backend/m710_moveit_worker"); do kill "$p" 2>/dev/null; done; sleep 5
  return $rc
}
until e2e ui_sweep outputs/workbench/single_carton.field_obsR_software_gap_20261207_ui_sweep.json; [ $? -ne 99 ]; do :; done
until e2e 20261208 "$V8"; [ $? -ne 99 ]; do :; done
"$PY" "$MAIN/docs/evidence/20261206_round3/scripts/compare_e2e.py" ui_sweep="$Q/e2e-ui_sweep" 20261208="$Q/e2e-20261208" \
  --output "$Q/e2e-compare.json" > "$Q/e2e-compare.log" 2>&1
echo ALL_DONE_R4F >> "$Q/queue.log"
