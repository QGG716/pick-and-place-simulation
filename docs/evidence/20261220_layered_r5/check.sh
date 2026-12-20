#!/usr/bin/env bash
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
export PYTHONPATH="${R5_SOURCE_DIR:-$PWD/src}:$PWD" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-155}" M710_MOVEIT_INSTALL_PREFIX="$PWD/install/moveit-dev24"
.venv-workbench/bin/python -m pytest -q -o pythonpath= -p no:cacheprovider \
 tests/test_layered*py tests/test_belt_release_20261211.py tests/test_base_shift_y_belt_tool_yz_20261213.py \
 tests/test_top_grip_lazy_screen_20261217.py tests/test_top_grip_upper_arm_gate_20261217.py \
 tests/test_top_grip_one_placement_20261217.py tests/test_region_point_window_20261218.py \
 tests/test_lift_board_20261216.py tests/test_single_carton_lift_sensor.py \
 tests/test_lift_workbench_20261216.py tests/test_site_mechanism.py \
 tests/test_detach_transfer_one_segment_20261202.py tests/test_via_blend_20261201.py \
 tests/test_eco65_empty_withdrawal.py tests/test_direct_next_edge_align_20261209.py \
 tests/test_viewer_failure_paths_20261210.py tests/test_single_carton_scene_motion.py \
 tests/test_single_carton_blocker_viewer.py
