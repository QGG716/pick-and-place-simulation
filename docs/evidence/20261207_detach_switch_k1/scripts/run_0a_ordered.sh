#!/bin/bash
# 2026-12-07 k1 queue: one ordered 0a pass (25 records x 1), same replay command and environment as
# docs/evidence/20261205_round2/scripts/run_0a_prefix.sh (REPS=1), with three differences found on this queue's first
# 0a-base pass (the field UI opened twice and two records were killed and skipped; the pass's cross-cycle inheritance
# then changed the plans of two later records, bf0ab8b6 and f2482243):
#  1. a record killed because the field UI started is rerun in order once the UI is closed, after restoring the pass's
#     cross-cycle-inheritance.json to its state before that record (the pass keeps the full ordered chain);
#  2. the UI and other measurements are checked again right before every launch (after the load wait);
#  3. before every record it also waits while another offline measurement or pytest runs; a record that still overlapped
#     one (started during it) is listed in overlap.log for exclusion from the drift statistics.
# Env: TREE, PREFIX, CFG, O. No device, nothing executable.
MAIN="/home/jd/下载/code/eco65 pick and place"
cd "$TREE" || exit 1
export M710_MOVEIT_INSTALL_PREFIX="$TREE/install/${PREFIX:?}" PYTHONPATH="$TREE/src" ECO65_TIMING=1
PY="$MAIN/.venv-workbench/bin/python"
OLD=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
NEW=/home/jd/eco65-field/20261202-2dceba8/outputs/single_carton
TASKS="0289b141 16729295 21610fb9 351f1175 3709759c 3ce03836 3d6ec7b8 420ff275 4503c9b9 605c05c3 8e3bee4a 98dc1d9d a4fd78b6 bf0ab8b6 c2d4e64c c3752a7c ca7a7716 ca7aee32 cbf75e19 cd9da9ce ee697260 f11ee239 f2482243 f3af28e1 ffbc8032"
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; }
others() { pgrep -af "replay_single_carton_record|batch_feasibility|perception_path_bench|e2e_fake_io_job|machine_equivalence|pytest|colcon|m710_clearance_test|check_eco65_single_carton_native" \
           | grep -v "q20261207k1" | grep -v pgrep | grep -q .; }
ready() {
  while :; do
    while ui || others; do echo "$(date +%T) waiting: $(ui && echo 'field UI ')$(others && echo 'other measurement')" >> "$O/guard.log"; sleep 30; done
    while [ "$(cut -d' ' -f1 /proc/loadavg | cut -d. -f1)" -ge 3 ]; do sleep 10; done
    ui || others || return 0
  done
}
D="$O/rep1"; mkdir -p "$D"; INH="$D/cross-cycle-inheritance.json"
for t in $TASKS; do
  out="$D/$t"
  while [ ! -f "$out/replay-report.json" ]; do
    ready
    rm -rf -- "$out"
    if [ -f "$INH" ]; then cp -p "$INH" "$O/inheritance-before-$t.json"; else rm -f "$O/inheritance-before-$t.json"; fi
    rec=$(ls -d "$NEW/${t}"*/ 2>/dev/null | head -1); start=()
    [ -z "$rec" ] && { rec=$(ls -d "$OLD/${t}"*/ | head -1); start=(--start-arm-deg 60 -110 30 90 -87.3); }
    echo "$(date +%T) $t start" >> "$O/guard.log"
    setsid timeout 900 "$PY" tools/replay_single_carton_record.py "$rec" --config "$CFG" --frozen-scene --plan-cycle-entry --prewarm-workers "${start[@]}" --output "$out" > "$D/$t.log" 2>&1 &
    pid=$!; killed=0; overlap=0
    while kill -0 "$pid" 2>/dev/null; do
      if ui; then kill -TERM -- -"$pid"; sleep 2; kill -KILL -- -"$pid" 2>/dev/null; killed=1; echo "$(date +%T) killed $t: field UI started" >> "$O/guard.log"; fi
      others && overlap=1
      sleep 1
    done
    wait "$pid"; rc=$?; echo "rep1 $t exit $rc"
    if [ $killed = 1 ] || [ ! -f "$out/replay-report.json" ]; then
      rm -rf -- "$out"
      if [ -f "$O/inheritance-before-$t.json" ]; then cp -p "$O/inheritance-before-$t.json" "$INH"; else rm -f "$INH"; fi
      echo "$(date +%T) $t rerun pending (killed=$killed rc=$rc), inheritance restored" >> "$O/guard.log"
      [ $killed = 0 ] && { echo "$(date +%T) $t failed without a kill (rc=$rc) - not retried" >> "$O/guard.log"; break; }
    elif [ $overlap = 1 ]; then
      echo "$t $(date +%T) overlapped another measurement" >> "$O/overlap.log"
    fi
  done
done
echo ALL_DONE
