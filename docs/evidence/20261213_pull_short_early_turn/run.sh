#!/bin/bash
# Offline runs of 2026-12-13 "尝试缩短外拉、提前转身这两个办法" (variants of make_variants.py). Offline only, nice 19, own ROS
# domain, dev21. Robot base 0.15 m along -X (whole unit, --stack-closer-m 0.15), front grip, --direct-next batches:
#   short_top / early_top: top layer of job 51dcb764 (frame 0860883c), up to 3 cartons;
#   short_l2 / early_l2: second layer (frame ae234be9), up to 2 cartons.
cd "/home/jd/下载/code/eco65 pick and place"
T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton; W=outputs/workbench
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-44} M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for mode in "$@"; do
  case $mode in
    short_*) V=$W/single_carton.field_obsR_20261213_box233_pull_short_analysis.json; o=outputs/pull-short-early-turn-20261213/short;;
    early_*) V=$W/single_carton.field_obsR_20261213_box233_early_turn_analysis.json; o=outputs/pull-short-early-turn-20261213/early;;
    *) echo "unknown mode $mode"; continue;;
  esac
  case $mode in
    *_top) rec=$T/0860883c*; o=$o/dcbb19bc; n=3;;
    *_l2) rec=$T/ae234be9*; o=$o/e0db8266; n=2;;
  esac
  [ -d $o/batch ] && continue; mkdir -p $o; echo "== $mode"
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $rec --config $V --scene-only --output $o/scene --stack-closer-m 0.15 > $o.scene.log 2>&1 || { echo "SCENE_FAILED"; tail -3 $o.scene.log; continue; }
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons $n --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -4 | cut -c1-220
done
echo RUN_DONE
