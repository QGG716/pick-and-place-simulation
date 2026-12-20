#!/usr/bin/env bash
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
export PYTHONPATH="$PWD/src" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv-workbench/bin/python -m pytest -q \
 tests/test_layered_second_round_20261220.py tests/test_layered_pick_20261219.py \
 tests/test_belt_release_20261211.py tests/test_base_shift_y_belt_tool_yz_20261213.py \
 tests/test_top_grip_lazy_screen_20261217.py tests/test_top_grip_upper_arm_gate_20261217.py \
 tests/test_top_grip_one_placement_20261217.py tests/test_region_point_window_20261218.py \
 tests/test_lift_board_20261216.py tests/test_single_carton_lift_sensor.py \
 tests/test_lift_workbench_20261216.py tests/test_site_mechanism.py -p no:cacheprovider
