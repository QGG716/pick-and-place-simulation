#!/bin/bash
# Front grip of round 4 (frame ae234be9 / observation e0db8266) without the stack pulled closer, with and without the
# upper-arm gate (analysis variants from make_gate_off_variants.py). Offline only, nice 19, own ROS domain.
cd "/home/jd/下载/code/eco65 pick and place"
T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton; O=outputs/front-gate-20261212; W=outputs/workbench
export ROS_DOMAIN_ID=46 M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for v in speed_half speed_half_gate180_analysis_20261212 box233_gate180_analysis_20261212 speed_half_gate65_analysis_20261212 speed_half_gate90_analysis_20261212; do
  o=$O/$v/e0db8266; [ -d $o/batch ] && continue; mkdir -p $O/$v
  echo "== $v"
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $T/ae234be9* --config $W/single_carton.field_obsR_20261211_$v.json --scene-only --output $o/scene > $o.scene.log 2>&1
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $W/single_carton.field_obsR_20261211_$v.json --output $o/batch --max-cartons 2 --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -3 | cut -c1-220
done
echo SWEEP_DONE
