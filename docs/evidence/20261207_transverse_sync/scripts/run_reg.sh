#!/bin/bash
# run_reg.sh TREE OUT : directed regression set of task 2026-12-07 transverse sync (the 12-07 set + cycle / debug /
# start-release tests touched by this task + the new tests when present), nice 19.
MAIN="/home/jd/下载/code/eco65 pick and place"
cd "$1" || exit 1
export M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev19" PYTHONPATH="$1/src:$1/tests"
T="tests/test_default_size_support_record_20261207.py tests/test_single_carton_stack_support.py tests/test_single_carton_vision_policies.py tests/test_single_carton_geometry_robustness.py tests/test_detach_transfer_one_segment_20261202.py tests/test_observation_release_separate_20261202.py tests/test_single_carton_planner.py tests/test_software_gap_round2_20261205.py tests/test_software_gap_round4_20261206.py tests/test_support_front_pull_20261207.py tests/test_single_carton_cycle.py tests/test_single_carton_debug_obstacles.py tests/test_single_carton_start_release_cycle.py tests/test_single_carton_lift_sensor.py tests/test_site_mechanism.py"
for f in tests/test_transverse_sync_20261207.py tests/test_rs485_bus_20261207.py; do [ -f "$f" ] && T="$T $f"; done
ulimit -v 12000000
timeout 3600 nice -n 19 "$MAIN/.venv-workbench/bin/python" -m pytest -q -rf -p no:cacheprovider $T > "$2" 2>&1
echo "exit $?" >> "$2"
