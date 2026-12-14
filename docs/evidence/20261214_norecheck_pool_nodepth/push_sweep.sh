#!/bin/bash
# Offline: third-layer right carton (field tree fbe072a) planned with the stack moved D nearer (+X); own ROS domain, nice 19.
WT="/home/jd/下载/code/eco65 pick and place/outputs/eight-carton-20261213"; cd "$WT"
export PYTHONPATH="$WT/src" ROS_DOMAIN_ID=47 M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
T=/home/jd/eco65-field/20261214-fbe072a/outputs/single_carton
V=outputs/workbench/single_carton.field_obsR_20261214_eight_nostop.json
OUT=outputs/eight-carton-20261213/push_sweep_20261214; mkdir -p $OUT
for rec in b7f6a343 c6da7e59; do
  for D in 0 0.03 0.05 0.07; do
    o=$OUT/$rec-d$(python3 -c "print(round($D*100))"); [ -d $o ] && continue
    args=(); [ "$D" != "0" ] && args=(--stack-closer-m $D)
    s=$(date +%s.%N)
    nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $(ls -d $T/$rec*) --config $V --targets 0 --output $o "${args[@]}" > $o.log 2>&1
    echo "$rec D=$D exit=$? wall=$(python3 -c "import time;print(round(time.time()-$s,1))")"
  done
done
echo SWEEP_DONE
