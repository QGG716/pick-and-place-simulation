#!/bin/bash
# Bottom layer of job 51dcb764 after the second layer is taken (synthetic frame of make_bottom_frame.py), robot base moved
# 0.15 m along base -X (= --stack-closer-m 0.15): front grip (variant _box233, --front-grip all: box recovery binds these
# cartons to their top once it is seen, so they are bound back to their measured front) and top grip (variant
# _box233_top_touch, --top-grip all: already top-bound, left as recovered); front_gate180 = front with the analysis variant
# without the upper-arm gate (make_gate_off_variants.py of 20261212_base_shift_top_touch); batch of up to 3 cartons from the frame with --direct-next. Offline only, nice 19, own ROS domain.
cd "/home/jd/下载/code/eco65 pick and place"
O=outputs/base-shift-layers-20261212; F=$O/bottom-frame; D=${D:-0.15}; tag=d$(printf '%03d' $(python3 -c "print(round($D*100))"))
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-45} M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for mode in "$@"; do
  case $mode in
    front) V=outputs/workbench/single_carton.field_obsR_20261211_box233.json; extra=(--front-grip all);;
    front_gate180) V=outputs/workbench/single_carton.field_obsR_20261211_box233_gate180_analysis_20261212.json; extra=(--front-grip all);;
    top) V=outputs/workbench/single_carton.field_obsR_20261212_box233_top_touch.json; extra=(--top-grip all);;
    *) echo "unknown mode $mode"; continue;;
  esac
  o=$O/bottom-$mode/$tag; [ -d $o/batch ] && continue; mkdir -p $o; echo "== bottom $mode $tag"
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $F --config $V --scene-only --output $o/scene --stack-closer-m $D "${extra[@]}" > $o.scene.log 2>&1 || { echo "SCENE_FAILED"; tail -3 $o.scene.log; continue; }
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons 3 --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -4 | cut -c1-220
done
echo RUN_DONE
