#!/bin/bash
# run_directed.sh TREE OUT : directed pytest set of the 2026-12-08 merge (nice 10, install/moveit-dev20)
MAIN="/home/jd/下载/code/eco65 pick and place"
cd "$1" || exit 1
export M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev20" PYTHONPATH="$1/src:$1/tests"
T=""
for f in test_default_size_support_record_20261207 test_single_carton_stack_support test_single_carton_vision_policies \
  test_single_carton_geometry_robustness test_detach_transfer_one_segment_20261202 test_observation_release_separate_20261202 \
  test_single_carton_planner test_software_gap_round2_20261205 test_software_gap_round4_20261206 test_support_front_pull_20261207 \
  test_batch_taken_presence_20261207 test_software_gap_20261203 test_continuous_job test_grip_failure_record_and_continue_20261201 \
  test_field_support_standing_20261207 test_grip_failed_skip_right_tie_20261207 test_batch_unseen_behind_20261206 \
  test_view_support_front_pull_20261208 test_single_carton_scene_gpu test_single_carton_scene_motion test_single_carton_scene_view \
  test_plan_process_20261205 test_round3_small_20261206 test_brain_vlm test_single_carton_remote_detector \
  test_single_carton_standing_observation test_eco65_batch_task test_single_carton_field_batch_20261126b; do
  [ -f tests/$f.py ] && T="$T tests/$f.py" || echo "missing $f" >> "$2.missing"
done
ulimit -v 24000000
timeout 5400 nice -n 10 "$MAIN/.venv-workbench/bin/python" -m pytest -q -rf -p no:cacheprovider $T > "$2" 2>&1
echo "exit $?" >> "$2"
for f in test_continuous_ui_status test_ui_process_work_round3_20261206; do
  [ -f tests/$f.py ] || continue
  timeout 1200 nice -n 10 "$MAIN/.venv-workbench/bin/python" -m pytest -q -rf -p no:cacheprovider tests/$f.py > "$2.$f" 2>&1
  echo "exit $?" >> "$2.$f"
done
echo DONE > "$2.done"
