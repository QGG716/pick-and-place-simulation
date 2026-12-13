#!/bin/bash
# Offline runs of 2026-12-13 (variants of make_variants.py). Offline only, nice 19, own ROS domain, dev21.
#   y05 / y10 / y15: top layer of job 51dcb764 (frame 0860883c), robot base 0.15 m along -X (whole unit, --stack-closer-m
#     0.15) and 0.05 / 0.10 / 0.15 m along -Y (robot alone: --stack-shift-y-m d + variant _box233_ybaseNN), front grip,
#     batch of up to 3 cartons with --direct-next.
#   tool_yz: second layer (frame ae234be9), base 0.15 m along -X, front grip, release on a transverse belt with the tool
#     parallel to the base YZ plane (variant _box233_belt_tool_yz), batch of up to 2 cartons with --direct-next;
#   tool_yz_low: the same with the carton bottom at z -0.12 m (variant _box233_belt_tool_yz_low).
cd "/home/jd/下载/code/eco65 pick and place"
T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton; W=outputs/workbench
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-44} M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for mode in "$@"; do
  case $mode in
    y05|y10|y15) d=0.${mode:1}; V=$W/single_carton.field_obsR_20261211_box233_ybase${mode:1}_analysis_20261213.json
       rec=$T/0860883c*; o=outputs/base-shift-y-20261213/x015-$mode/dcbb19bc; n=3; extra=(--stack-closer-m 0.15 --stack-shift-y-m $d);;
    tool_yz) V=$W/single_carton.field_obsR_20261213_box233_belt_tool_yz.json
       rec=$T/ae234be9*; o=outputs/belt-tool-yz-20261213/d015/e0db8266; n=2; extra=(--stack-closer-m 0.15);;
    tool_yz_low) V=$W/single_carton.field_obsR_20261213_box233_belt_tool_yz_low.json
       rec=$T/ae234be9*; o=outputs/belt-tool-yz-20261213/d015-low/e0db8266; n=2; extra=(--stack-closer-m 0.15);;
    *) echo "unknown mode $mode"; continue;;
  esac
  [ -d $o/batch ] && continue; mkdir -p $o; echo "== $mode"
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $rec --config $V --scene-only --output $o/scene "${extra[@]}" > $o.scene.log 2>&1 || { echo "SCENE_FAILED"; tail -3 $o.scene.log; continue; }
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons $n --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -4 | cut -c1-220
done
echo RUN_DONE
