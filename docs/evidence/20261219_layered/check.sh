#!/usr/bin/env bash
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
export PYTHONPATH="$PWD/src" ROS_DOMAIN_ID="${ECO65_OFFLINE_DOMAIN:-108}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export M710_MOVEIT_INSTALL_PREFIX="$(readlink -f install/moveit-dev24)"
PY=.venv-workbench/bin/python
C=/home/jd/eco65-field/20261218-ed7b5b3-slow/outputs/workbench/single_carton.field_obsR_20261218_merged_lift_gemini335l.calib-20261216-144109-5bf5f7.json
xvfb-run -a "$PY" -m pytest -q \
    tests/test_layered_pick_20261219.py \
    tests/test_belt_release_20261211.py \
    tests/test_base_shift_y_belt_tool_yz_20261213.py \
    tests/test_top_grip_lazy_screen_20261217.py \
    tests/test_top_grip_upper_arm_gate_20261217.py \
    tests/test_top_grip_one_placement_20261217.py \
    tests/test_region_point_window_20261218.py \
    tests/test_third_layer_20261216.py \
    tests/test_lift_board_20261216.py \
    tests/test_lift_workbench_20261216.py \
    tests/test_stack_closer_top_grip_20261211.py \
    tests/test_observation_release_separate_20261202.py \
    tests/test_preplan_early_end_20261218.py \
    tests/test_ranking_inputs_after_screen_20261217.py \
    tests/test_stop_then_new_job_20261216.py \
    tests/test_base_shift_top_touch_20261212.py \
    tests/test_unresolved_top_face_20261218.py
xvfb-run -a "$PY" -m pytest -q \
    tests/test_single_carton_*.py \
    tests/test_controlled_status_ui.py \
    tests/test_controlled_read_ui.py \
    tests/test_controlled_execution.py \
    tests/test_controlled_payload_setting.py \
    tests/test_controlled_goal_planning.py \
    tests/test_workbench_readonly.py \
    tests/test_workbench_coordinates.py \
    tests/test_workbench_installation.py
source /opt/ros/humble/setup.bash
build/moveit-dev24/m710_clearance_test optimized
build/moveit-dev24/m710_clearance_test reference
"$PY" tools/check_eco65_single_carton_native.py
"$PY" tools/check_eco65_single_carton_native.py --config "$C"
