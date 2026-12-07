#!/bin/bash
# Task 2026-12-07 support_front_pull: offline replays V0-V3 (+V2b) of the 25 0a records and field frame be8ad081.
# Fixed measurement tree TREE (the commit with the three switches), dev19, production mode, one pass per variant,
# no --frozen-scene (box recovery and scene rebuilt), --plan-cycle-entry --prewarm-workers, ECO65_TIMING=1, nice 19.
# Before every record it waits while a field workbench UI or another offline measurement runs and while the load is
# >= 3; a record killed because a field UI started is rerun in order with the pass's cross-cycle inheritance restored.
# No device, nothing executable.
MAIN="/home/jd/下载/code/eco65 pick and place"
TREE=${TREE:?}; Q=${Q:?}; PREFIX=moveit-dev19
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
BE8=/home/jd/eco65-field/20261207-c3051ff/outputs/single_carton/8160fb01127d4fadb5f3b5d3fd6b374e
TASKS=${TASKS:-"0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"}
VARIANTS=${VARIANTS:-"V0 V3 H V1 V2 V2b"}
BASE=${BASE:-/home/jd/eco65-measure/20261207-df5478b-base}   # criterion h: the code before this task
cfg() { case $1 in V0) echo single_carton.field_obsR_20261207_default_size;; V1) echo single_carton.field_obsR_20261208_sfp_V1_support_front;;
  V2) echo single_carton.field_obsR_20261208_sfp_V2_pull;; V2b) echo single_carton.field_obsR_20261208_sfp_V2b_pull_two_clearances;;
  V3) echo single_carton.field_obsR_20261208_support_front_pull;; esac; }
ui_now() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
# A field UI stays up: confirmed by a second look 2 s later (another session's short-lived module run is not a UI).
ui() { ui_now && { sleep 2; ui_now; }; }
# Waits for other timing-sensitive offline measurements only (replays, batch feasibility, machine check, native checks);
# other sessions' pytest / builds and the load average are not waited for (this queue's planning times are reference
# only, its motion durations are deterministic outputs; every replay runs at nice 19).
others() { pgrep -af "replay_single_carton_record|batch_feasibility|perception_path_bench|e2e_fake_io_job|machine_equivalence|m710_clearance_test|check_eco65_single_carton_native" \
           | grep -v "q20261207sfp" | grep -v pgrep | grep -q .; }
ready() {
  while :; do
    while ui || others; do echo "$(date +%T) waiting: $(ui && echo 'field UI ')$(others && pgrep -af 'replay_single_carton_record|batch_feasibility|machine_equivalence|m710_clearance_test|check_eco65' | grep -v q20261207sfp | grep -v pgrep | head -1 | cut -c1-120)" >> "$Q/guard.log"; sleep 20; done
    ui || others || return 0
  done
}
cd "$TREE" || exit 1
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" ECO65_TIMING=1
# Fairness with the round 4 / k1 measurement queues (they start only when nothing else measures and the load is
# below 3): after every 3 records of this queue, when the 1-min load is below 4, wait up to 90 s for a k1 replay to
# start (it then runs alone, ready() waits for it).
COUNT=0
yield_to_k1() {
  COUNT=$((COUNT+1)); [ $((COUNT % 3)) -eq 0 ] || return 0
  ps -eo args | grep -q "^bash docs/evidence/20261207_detach_switch_k1/scripts/queue_k1.sh" || return 0
  # Only when k1 can start at all (it waits for a 1-min load below 3; other sessions' work often keeps it higher).
  [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -lt 4 ] || { echo "$(date +%T) yield skipped: load $(cut -d' ' -f1 /proc/loadavg)" >> "$Q/guard.log"; return 0; }
  local t=0
  while [ $t -lt 90 ]; do
    pgrep -af "replay_single_carton_record|batch_feasibility" | grep -q "q20261207k1\|_k5\|_k1" && { echo "$(date +%T) yielded: k1 measurement started" >> "$Q/guard.log"; return 0; }
    sleep 5; t=$((t+5))
  done
  echo "$(date +%T) yield window ended without a k1 start" >> "$Q/guard.log"
}
one() {  # one DIR OUT REC [extra args...]
  local D="$1" out="$2" rec="$3"; shift 3; local INH="$D/cross-cycle-inheritance.json" name; name=$(basename "$out")
  mkdir -p "$D"
  while [ ! -f "$out/replay-report.json" ]; do
    ready
    rm -rf -- "$out"
    if [ -f "$INH" ]; then cp -p "$INH" "$D/inheritance-before-$name.json"; else rm -f "$D/inheritance-before-$name.json"; fi
    echo "$(date +%T) start $out" >> "$Q/guard.log"
    setsid timeout 900 nice -n 19 "$PY" tools/replay_single_carton_record.py "$rec" --plan-cycle-entry --prewarm-workers "$@" --output "$out" > "$out.log" 2>&1 &
    local pid=$! killed=0 overlap=0
    while kill -0 "$pid" 2>/dev/null; do
      if ui; then kill -TERM -- -"$pid"; sleep 2; kill -KILL -- -"$pid" 2>/dev/null; killed=1; echo "$(date +%T) killed $out: field UI started" >> "$Q/guard.log"; fi
      others && overlap=1
      sleep 1
    done
    wait "$pid"; local rc=$?
    if [ $killed = 1 ] || [ ! -f "$out/replay-report.json" ]; then
      [ -f "$D/inheritance-before-$name.json" ] && cp -p "$D/inheritance-before-$name.json" "$INH" || rm -f "$INH"
      echo "$(date +%T) $out rerun pending (killed=$killed rc=$rc)" >> "$Q/guard.log"
      [ $killed = 0 ] && { echo "$(date +%T) $out failed without a kill (rc=$rc) - not retried" >> "$Q/guard.log"; break; }
    elif [ $overlap = 1 ]; then echo "$out $(date +%T) overlapped another measurement" >> "$Q/overlap.log"; fi
  done
  yield_to_k1
}
echo "$(date +%F' '%T) queue sfp start tree $TREE ($(git -C "$TREE" rev-parse --short HEAD)) variants $VARIANTS" >> "$Q/queue.log"
scene_only() {  # scene_only TREE OUT REC [args]: boxes and scene only (criterion h), same guard
  local T="$1" out="$2" rec="$3"; shift 3
  while [ ! -f "$out/site-scene.json" ]; do
    ready; rm -rf -- "$out"; mkdir -p "$(dirname "$out")"
    (cd "$T" && M710_MOVEIT_INSTALL_PREFIX="$T/install/$PREFIX" PYTHONPATH="$T/src" setsid timeout 900 nice -n 19 "$PY" tools/replay_single_carton_record.py "$rec" --scene-only "$@" --output "$out" > "$out.log" 2>&1) &
    local pid=$! killed=0
    while kill -0 "$pid" 2>/dev/null; do
      if ui; then pkill -TERM -f -- "--output $out\b"; sleep 2; pkill -KILL -f -- "--output $out\b"; killed=1; fi; sleep 1; done
    wait "$pid"; [ $killed = 0 ] && [ ! -f "$out/site-scene.json" ] && { echo "$(date +%T) $out scene-only failed" >> "$Q/guard.log"; break; }
  done
}
for V in $VARIANTS; do
  [ -f "$Q/$V.done" ] && continue
  if [ "$V" = HD ]; then
    # criterion h, plans: every switch off, deterministic search, the code before the task (BASE) and this tree
    echo "$(date +%T) HD start (deterministic plans, base $BASE vs tree)" >> "$Q/queue.log"
    C=outputs/workbench/single_carton.offline_sfp_h_V0_deterministic.json
    for side in base new; do
      T=$TREE; [ $side = base ] && T=$BASE
      for t in $TASKS; do
        rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
        [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
        (cd "$T" && export M710_MOVEIT_INSTALL_PREFIX="$T/install/$PREFIX" PYTHONPATH="$T/src" && one "$Q/HD/$side/rep1" "$Q/HD/$side/rep1/$t" "$rec" --config "$C" "${start[@]}")
      done
    done
    touch "$Q/HD.done"; echo "$(date +%T) HD done" >> "$Q/queue.log"; continue
  fi
  if [ "$V" = H ]; then
    echo "$(date +%T) H start (scene-only, base $BASE vs tree, V0 configuration)" >> "$Q/queue.log"
    C="outputs/workbench/$(cfg V0).json"
    for t in $TASKS be8ad081; do
      if [ $t = be8ad081 ]; then rec=$BE8; start=(); else rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
        [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }; fi
      scene_only "$BASE" "$Q/H/base/$t" "$rec" --config "$C" "${start[@]}"
      scene_only "$TREE" "$Q/H/new/$t" "$rec" --config "$C" "${start[@]}"
    done
    touch "$Q/H.done"; echo "$(date +%T) H done" >> "$Q/queue.log"; continue
  fi
  C="outputs/workbench/$(cfg $V).json"; echo "$(date +%T) $V start ($C)" >> "$Q/queue.log"
  for t in $TASKS; do
    rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    one "$Q/$V/rep1" "$Q/$V/rep1/$t" "$rec" --config "$C" "${start[@]}"
  done
  one "$Q/$V/be8-left" "$Q/$V/be8-left/be8ad081" "$BE8" --config "$C" --targets 2,3
  one "$Q/$V/be8-right" "$Q/$V/be8-right/be8ad081" "$BE8" --config "$C" --targets 3
  touch "$Q/$V.done"; echo "$(date +%T) $V done" >> "$Q/queue.log"
done
echo ALL_DONE_SFP >> "$Q/queue.log"
