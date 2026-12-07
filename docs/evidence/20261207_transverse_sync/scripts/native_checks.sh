#!/bin/bash
# AGENTS 11-16 section 7 directed native checks for task 2026-12-07 (native code unchanged): dev19 build/install, ROS sourced.
MAIN="/home/jd/下载/code/eco65 pick and place"; TREE="$MAIN/outputs/transverse-sync-20261207"; O=${O:?}
cd "$TREE"; source /opt/ros/humble/setup.bash
for mode in optimized reference; do
  timeout 3600 nice -n 10 "$MAIN/build/moveit-dev19/m710_clearance_test" $mode > "$O/m710_clearance_test-$mode.log" 2>&1; echo "m710_clearance_test $mode exit $?" >> "$O/summary.log"
done
M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev19" PYTHONPATH="$TREE/src" timeout 3600 nice -n 10 "$MAIN/.venv/bin/python" tools/check_eco65_single_carton_native.py \
  --output "$O/check_eco65_single_carton_native" > "$O/check_eco65_single_carton_native.log" 2>&1
echo "check_eco65_single_carton_native exit $?" >> "$O/summary.log"
echo ALL_DONE_NATIVE >> "$O/summary.log"
