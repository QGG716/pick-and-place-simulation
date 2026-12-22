OUT="/home/jd/下载/code/eco65 pick and place/outputs/field-integration-20261221/outputs/field-candidate/shift-20261222"; mkdir -p "$OUT"
export M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev24" ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$OUT/ros" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
F=/home/jd/eco65-field; NEW=$F/20261222-b9c35f3; OLD=$F/20261222-8b4e498; CF=outputs/workbench/single_carton.field_obsR_20261221_layered_lift_gemini335l.calib-20261216-144109-5bf5f7.json
J0=$(ls $NEW/outputs/single_carton/jobs | wc -l)
r(){ # name tree record target shift dom cpus
 [ "$(ls $NEW/outputs/single_carton/jobs | wc -l)" = "$J0" ] || { echo "$1 SKIP field job" >> "$OUT/sum.txt"; return; }
 cd $2; PYTHONPATH=$2/src:$2/tools ROS_DOMAIN_ID=$6 setsid nice -n 10 taskset -c $7 timeout 130 .venv-workbench/bin/python tools/replay_single_carton_record.py $3 --config $2/$CF --prewarm-workers --plan-cycle-entry --planning-deadline-s 60 --targets $4 --stack-closer-m=$5 --output "$OUT/$1" > "$OUT/$1.log" 2>&1
 python3 - "$OUT/$1" "$1" >> "$OUT/sum.txt" <<'P'
import json,sys
try: r=json.load(open(sys.argv[1]+'/replay-report.json')); p=r['plan_cycle_entry']; print(sys.argv[2],p['outcome'],p['entry_to_plan_ready_s'],str(r.get('plan_cycle_entry_error') or '')[:130])
except Exception as e: print(sys.argv[2],'NOREPORT',e)
P
}
A=$NEW/outputs/single_carton/$(ls $NEW/outputs/single_carton | grep ^bb8f46a2); B=$F/20261222-39fb1ee/outputs/single_carton/$(ls $F/20261222-39fb1ee/outputs/single_carton | grep ^420f888d)
R=$OLD/outputs/single_carton/$(ls $OLD/outputs/single_carton | grep ^9ac6b409); L=$OLD/outputs/single_carton/$(ls $OLD/outputs/single_carton | grep ^18471985)
(r new-left-0 $NEW $A 0 0 181 0-5; r new-left-m20 $NEW $A 0 -0.02 181 0-5; r new-left-m35 $NEW $A 0 -0.035 181 0-5; r old-left-0 $OLD $B 0 0 181 0-5; r old-left-m35 $OLD $B 0 -0.035 181 0-5; r new-goodleft-p20 $NEW $L 0 0.02 181 0-5; r new-goodleft-p35 $NEW $L 0 0.035 181 0-5) &
(r new-right-0 $NEW $A 1 0 182 6-11; r new-right-m20 $NEW $A 1 -0.02 182 6-11; r new-right-m35 $NEW $A 1 -0.035 182 6-11; r old-right-0 $OLD $B 1 0 182 6-11; r old-right-m35 $OLD $B 1 -0.035 182 6-11; r new-goodright-p20 $NEW $R 1 0.02 182 6-11; r new-goodright-p35 $NEW $R 1 0.035 182 6-11) &
wait; echo SHIFTDONE >> "$OUT/sum.txt"
