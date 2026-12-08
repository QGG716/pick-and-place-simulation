#!/bin/bash
# Offline replays of the merged field variant (no device, NOT_EXECUTABLE), from the field tree TREE, install/moveit-dev20.
#  A    11d94875 round 3, frame 6071ad08 (task bdb36840): field NO_COMPLETE_PLAN (detach payload-support penetration);
#       _support_skip_rebind PLAN_READY 18.8 s (docs/evidence/20261207_field_support_standing)
#  B-L  d1845009, frame be8ad081 (task 8160fb01), targets 2,3 (left first)    support_front_pull V3: PLAN_READY, own support 0
#  B-R  same frame, target 3 (right)                                         support_front_pull V3: PLAN_READY
#  C/D  0a a4fd78b6, f2482243 (long edge inward, own support hit in V0)      support_front_pull V3: PLAN_READY, release point 0
# Each record in its own output folder (no cross-cycle inheritance between them; the store lives in the output's parent,
# never in a field tree's record root). Waits while a field UI or another offline measurement runs.
# Usage: run_replays.sh TREE OUT [CONFIG]  (TREE = a checkout of the commit, CONFIG default = TREE's field variant)
TREE=${1:?}; OUT=${2:?}
MAIN="/home/jd/下载/code/eco65 pick and place"; PY="$MAIN/.venv-workbench/bin/python"
V=${3:-$TREE/outputs/workbench/single_carton.field_obsR_20261208_field_merge.json}
export M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev20" PYTHONPATH="$TREE/src"
mkdir -p "$OUT"
busy() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v single_carton.plan_process | grep -v -- --ui-smoke | grep -q . \
         || pgrep -af "replay_single_carton_record|batch_feasibility|e2e_fake_io_job|machine_equivalence|m710_clearance_test|check_eco65_single_carton_native" \
            | grep -v "$OUT" | grep -v pgrep | grep -q .; }
run() {  # run NAME RECORD [extra args]
  local name="$1" rec="$2"; shift 2
  [ -f "$OUT/$name.done" ] && return
  while busy; do sleep 10; done
  echo "$(date +%T) $name start" >> "$OUT/queue.log"; mkdir -p "$OUT/$name"
  (cd "$TREE" && nice -n 5 timeout 1800 "$PY" tools/replay_single_carton_record.py "$rec" --config "$V" \
     --output "$OUT/$name/$name" --plan-cycle-entry --prewarm-workers "$@" > "$OUT/$name.log" 2>&1)
  echo "$(date +%T) $name exit $?" >> "$OUT/queue.log"; touch "$OUT/$name.done"
}
R11=/home/jd/eco65-field/20261207-a96a611/outputs/single_carton/bdb368402baa448492357b08931d201b
RBE=/home/jd/eco65-field/20261207-c3051ff/outputs/single_carton/8160fb01127d4fadb5f3b5d3fd6b374e
R0A=/home/jd/eco65-field/20261130-f931b41-wip/outputs/single_carton
run A "$R11"
run B-L "$RBE" --targets 2,3
run B-R "$RBE" --targets 3
run C-a4fd78b6 "$R0A/a4fd78b6fad1409183fd32f84ca0442c"
run D-f2482243 "$R0A/f2482243e28044e282790bf08459205e"
echo ALL_DONE >> "$OUT/queue.log"
