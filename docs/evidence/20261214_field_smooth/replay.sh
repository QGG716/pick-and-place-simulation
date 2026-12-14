#!/bin/bash
WT="$(cd "$(dirname "$0")/../../.." && pwd)"; cd "$WT"
export PYTHONPATH="$WT/src" ROS_DOMAIN_ID=48 M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
T=/home/jd/eco65-field/20261214-fbe072a/outputs/single_carton
S=/tmp/claude-1000/s/386549136017/scratchpad/smooth_replay
W=outputs/workbench
run(){ name=$1; rec=$2; cfg=$3; shift 3; o=$S/$name; [ -d $o ] && return; s=$(date +%s.%N)
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $(ls -d $T/$rec*) --config $cfg --output $o "$@" > $o.log 2>&1
  echo "$name exit=$? wall=$(python3 -c "import time;print(round(time.time()-$s,1))")"; }
run rot_norecheck 831da345 $W/single_carton.field_obsR_20261214_eight_norecheck.json --targets 0
run rot_smooth 831da345 $W/single_carton.field_obsR_20261214_eight_smooth.json --targets 0
run foam_smooth 930c593e $W/single_carton.field_obsR_20261214_eight_smooth.json --targets 0,1
run foam_noring 930c593e $S/smooth_noring.json --targets 0,1
echo REPLAY_DONE
