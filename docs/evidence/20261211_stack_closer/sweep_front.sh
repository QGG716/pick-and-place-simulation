cd "/home/jd/下载/code/eco65 pick and place"
T=/home/jd/eco65-field/20261211-06a8427/outputs/single_carton; O=outputs/stack-closer-20261211; V=outputs/workbench/single_carton.field_obsR_20261211_box233.json
for d in 0 0.05 0.10 0.15 0.20 0.25 0.30; do
  tag=d$(printf '%03d' $(python3 -c "print(round($d*100))"))
  if [ ! -d $O/$tag/dcbb19bc ]; then echo "== $tag top layer (0860883c)"; docs/evidence/20261211_stack_closer/run_frame.sh $T/0860883c* $V $O/$tag/dcbb19bc $d --max-cartons 3 --direct-next; fi
  if [ ! -d $O/$tag/e0db8266 ]; then echo "== $tag middle layer front (ae234be9)"; docs/evidence/20261211_stack_closer/run_frame.sh $T/ae234be9* $V $O/$tag/e0db8266 $d --max-cartons 2 --direct-next; fi
done
echo SWEEP_DONE
