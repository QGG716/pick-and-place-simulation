#!/bin/bash
# Usage: run_frame.sh <record dir> <variant json> <out dir> <stack closer m | 0> [batch_feasibility args...]
# Rebuilds the frame's geometry and scene with the variant (replay_single_carton_record.py --scene-only, the stack moved
# towards the robot when D > 0), then plans the frame's batch offline (batch_feasibility.py). Offline only, nice 19, own ROS domain.
set -e
rec=$1; cfg=$2; out=$3; d=$4; shift 4
export M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-44}
shift_args=(); [ "$d" != "0" ] && shift_args=(--stack-closer-m "$d")
mkdir -p "$(dirname "$out")"
nice -n 19 .venv/bin/python tools/replay_single_carton_record.py "$rec" --config "$cfg" --scene-only --output "$out/scene" "${shift_args[@]}" > "$out.scene.log" 2>&1
nice -n 19 .venv/bin/python tools/batch_feasibility.py "$out/scene" --config "$cfg" --output "$out/batch" "$@" > "$out.batch.log" 2>&1
grep '^{' "$out.batch.log" | tail -6
