#!/bin/bash
# Offline: rebound-top frames of field tree 20261214-fbe072a planned with eight_norecheck (every accepted sample raises the
# envelope) and eight_topenv (grip_face_policy.rebound_face_envelope); own ROS domain, nice 19, one replay at a time.
WT="/home/jd/下载/code/eco65 pick and place/outputs/eight-carton-20261213"; cd "$WT"
export PYTHONPATH="$WT/src" ROS_DOMAIN_ID=47 M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
T=/home/jd/eco65-field/20261214-fbe072a/outputs/single_carton
OUT=outputs/eight-carton-20261213/topenv_20261215; mkdir -p $OUT
run() {  # record variant D
  local rec=$1 v=$2 D=$3; local o=$OUT/$rec-$v-d$(python3 -c "print(round($D*100))"); [ -d $o ] && return
  local args=(); [ "$D" != "0" ] && args=(--stack-closer-m $D)
  local s=$(date +%s.%N)
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $(ls -d $T/$rec*) \
    --config outputs/workbench/single_carton.field_obsR_2026121${4}_eight_$v.json --targets 0 --output $o "${args[@]}" > $o.log 2>&1
  echo "$rec $v D=$D exit=$? wall=$(python3 -c "import time;print(round(time.time()-$s,1))")"
}
run c6da7e59 topenv 0 5
run b7f6a343 topenv 0 5
run 9e349af3 norecheck 0 4
run 9e349af3 topenv 0 5
run 930c593e topenv 0 5
run c6da7e59 topenv 0.03 5
run c6da7e59 topenv 0.07 5
echo REPLAY_DONE
