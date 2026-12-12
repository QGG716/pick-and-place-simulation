#!/bin/bash
# Top touch of round 4 cartons 0 / 1 (frame ae234be9) with the robot base moved D along base -X (= the stack moved +D,
# tools/replay_single_carton_record.py --stack-closer-m D), variant _box233_top_touch. Offline only, nice 19, own ROS domain.
cd "/home/jd/下载/code/eco65 pick and place"
T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton; O=outputs/base-shift-top-touch-20261212
V=outputs/workbench/single_carton.field_obsR_20261212_box233_top_touch.json
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-45} M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for d in "$@"; do
  tag=d$(printf '%03d' $(python3 -c "print(round($d*100))")); o=$O/$tag/e0db8266
  [ -d $o/batch ] && continue; mkdir -p $O/$tag; echo "== $tag"
  shift_args=(); [ "$d" != "0" ] && shift_args=(--stack-closer-m $d)
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $T/ae234be9* --config $V --scene-only --output $o/scene "${shift_args[@]}" --top-grip all > $o.scene.log 2>&1
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons 2 --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -3 | cut -c1-220
done
echo SWEEP_DONE
