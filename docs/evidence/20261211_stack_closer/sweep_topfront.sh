cd "/home/jd/下载/code/eco65 pick and place"
O=outputs/stack-closer-20261211-topfront; V=outputs/workbench/single_carton.field_obsR_20261211_box233_top_front.json
export ROS_DOMAIN_ID=45 M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21
for d in 0.30 0.25 0.35; do
  tag=d$(printf '%03d' $(python3 -c "print(round($d*100))")); o=$O/$tag/e0db8266; mkdir -p $O/$tag
  [ -d $o/batch ] && continue
  echo "== $tag top grip + front pull 0/1"
  # the scene of the top sweep (same frame, shift and rebinding)
  mkdir -p $o; cp -r outputs/stack-closer-20261211-top/$tag/e0db8266/scene $o/scene
  nice -n 19 .venv/bin/python tools/batch_feasibility.py $o/scene --config $V --output $o/batch --max-cartons 2 --direct-next > $o.batch.log 2>&1
  grep '^{' $o.batch.log | tail -3
done
echo SWEEP_DONE
