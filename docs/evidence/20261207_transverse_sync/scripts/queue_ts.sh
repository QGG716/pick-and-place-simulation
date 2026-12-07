#!/bin/bash
# Task 2026-12-07 transverse sync: offline replays. VA = offline variant (plan A, then plan B), 25 0a records in order,
# production mode; DB/DV = deterministic plan B identity check (current V3 vs the field variant), 5 records.
# Waits while a field workbench UI or another timing-sensitive offline measurement runs; a record killed because a field
# UI started is rerun. No device, nothing executable. nice 19.
MAIN="/home/jd/下载/code/eco65 pick and place"; TREE="$MAIN/outputs/transverse-sync-20261207"; Q=${Q:?}
PY="$MAIN/.venv-workbench/bin/python"; PREFIX=moveit-dev19
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton; NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS=${TASKS:-"0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"}
DET_TASKS=${DET_TASKS:-"0289b141 21610fb9 3709759c 98dc1d9d ffbc8032"}
cfg() { case $1 in VA) echo single_carton.offline_transverse_sync_plan_a_20261208;; DB) echo single_carton.offline_det_V3_base_20261208;;
  DV) echo single_carton.offline_det_transverse_sync_B_20261208;; esac; }
ui_now() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
ui() { ui_now && { sleep 2; ui_now; }; }
others() { pgrep -af "replay_single_carton_record|batch_feasibility|machine_equivalence|m710_clearance_test|check_eco65_single_carton_native" | grep -v "$Q" | grep -v pgrep | grep -q .; }
ready() { while ui || others; do echo "$(date +%T) waiting" >> "$Q/guard.log"; sleep 20; done; }
cd "$TREE" || exit 1
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/$PREFIX" PYTHONPATH="$TREE/src" ECO65_TIMING=1
one() {  # one DIR OUT REC [args]
  local D="$1" out="$2" rec="$3"; shift 3; local INH="$D/cross-cycle-inheritance.json" name; name=$(basename "$out"); mkdir -p "$D"
  while [ ! -f "$out/replay-report.json" ]; do
    ready; rm -rf -- "$out"
    if [ -f "$INH" ]; then cp -p "$INH" "$D/inheritance-before-$name.json"; else rm -f "$D/inheritance-before-$name.json"; fi
    echo "$(date +%T) start $out" >> "$Q/guard.log"
    setsid timeout 900 nice -n 19 "$PY" tools/replay_single_carton_record.py "$rec" --plan-cycle-entry --prewarm-workers "$@" --output "$out" > "$out.log" 2>&1 &
    local pid=$! killed=0
    while kill -0 "$pid" 2>/dev/null; do
      if ui; then kill -TERM -- -"$pid"; sleep 2; kill -KILL -- -"$pid" 2>/dev/null; killed=1; echo "$(date +%T) killed $out: field UI" >> "$Q/guard.log"; fi
      sleep 1
    done
    wait "$pid"; local rc=$?
    if [ $killed = 1 ] || [ ! -f "$out/replay-report.json" ]; then
      [ -f "$D/inheritance-before-$name.json" ] && cp -p "$D/inheritance-before-$name.json" "$INH" || rm -f "$INH"
      [ $killed = 0 ] && { echo "$(date +%T) $out failed rc=$rc, not retried" >> "$Q/guard.log"; break; }
    fi
  done
}
for V in ${VARIANTS:-VA DB DV}; do
  C="outputs/workbench/$(cfg $V).json"; echo "$(date +%T) $V start ($C)" >> "$Q/queue.log"
  list=$TASKS; [ "$V" != VA ] && list=$DET_TASKS
  for t in $list; do
    rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    one "$Q/$V" "$Q/$V/$t" "$rec" --config "$C" "${start[@]}"
  done
  echo "$(date +%T) $V done" >> "$Q/queue.log"
done
echo "$(date +%T) queue done" >> "$Q/queue.log"
