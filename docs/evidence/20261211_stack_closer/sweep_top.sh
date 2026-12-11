cd "/home/jd/下载/code/eco65 pick and place"
T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton; O=outputs/stack-closer-20261211-top; V=outputs/workbench/single_carton.field_obsR_20261211_box233_top.json
export ROS_DOMAIN_ID=45 M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for d in 0.25 0.30 0.20 0.15 0.35; do
  tag=d$(printf '%03d' $(python3 -c "print(round($d*100))")); o=$O/$tag/e0db8266
  [ -d $o/batch ] && continue
  echo "== $tag top grip 0/1 (ae234be9)"; mkdir -p $O/$tag
  nice -n 19 .venv/bin/python tools/replay_single_carton_record.py $T/ae234be9* --config $V --scene-only --output $o/scene --stack-closer-m $d --top-grip all > $o.scene.log 2>&1
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons 2 --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -3
done
echo SWEEP_DONE
