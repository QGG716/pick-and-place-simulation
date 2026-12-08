#!/bin/bash
# Offline replays for the 2026-12-07 field deployment (no device, NOT_EXECUTABLE), install/moveit-dev20.
#  A  11d94875 round 3 (frame 6071ad08, task bdb36840): field result NO_COMPLETE_PLAN, both cartons
#     detach SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION - with the field variant _default_size (control)
#     and with the new variant _support_skip_rebind
#  B  d1845009 frame be8ad081 (task 8160fb01): both cartons, new variant (12-07 10:3x with both switches on dev19:
#     SINGLE_CARTON_EXTRA_COLLISION_PERMISSION)
# Each replay waits until no other replay / measurement runs (other sessions share the machine).
MAIN="/home/jd/下载/code/eco65 pick and place"; W="$MAIN/outputs/field-20261207b"
OUT="$MAIN/outputs/field-20261207b-replay"; mkdir -p "$OUT"
PY="$MAIN/.venv-workbench/bin/python"
export M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev20"
busy() { pgrep -af "replay_single_carton_record|batch_feasibility|e2e_fake_io_job|perception_path_bench|machine_equivalence|m710_clearance_test|check_eco65_single_carton_native" \
         | grep -v "field-20261207b-replay" | grep -v pgrep | grep -q .; }
run() {  # run NAME RECORD CONFIG [extra args]
  local name="$1" rec="$2" cfg="$3"; shift 3
  [ -f "$OUT/$name.done" ] && return
  while busy; do sleep 10; done
  echo "$(date +%T) $name start" >> "$OUT/queue.log"
  (cd "$W" && PYTHONPATH="$W/src" nice -n 5 timeout 1800 "$PY" tools/replay_single_carton_record.py "$rec" --config "$cfg" \
     --output "$OUT/$name" --plan-cycle-entry "$@" > "$OUT/$name.log" 2>&1)
  echo "$(date +%T) $name exit $?" >> "$OUT/queue.log"; touch "$OUT/$name.done"
}
R11=/home/jd/eco65-field/20261207-a96a611/outputs/single_carton/bdb368402baa448492357b08931d201b
RBE=/home/jd/eco65-field/20261207-c3051ff/outputs/single_carton/8160fb01127d4fadb5f3b5d3fd6b374e
NEW=outputs/workbench/single_carton.field_obsR_20261207_support_skip_rebind.json
OLD=outputs/workbench/single_carton.field_obsR_20261207_default_size.json
run A-new "$R11" "$NEW"
run A-old "$R11" "$OLD"
run B-new "$RBE" "$NEW"
echo ALL_DONE >> "$OUT/queue.log"
