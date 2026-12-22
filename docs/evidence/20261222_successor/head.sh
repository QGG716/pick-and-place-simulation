# one.sh <out> <record> <target> <config> [extra]: single-carton replay, stops when a field job starts
W="/home/jd/下载/code/eco65 pick and place/outputs/field-integration-20261221"; cd "$W"
F=/home/jd/eco65-field/20261222-8b4e498/outputs/single_carton; O="$W/outputs/field-candidate/pairs-20261222"; mkdir -p "$O"
export PYTHONPATH="$W/src:$W/tools" M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev24" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${DOM:-154} OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR="$O/ros"
[ -e "$O/$1" ] && { echo "$1 exists"; exit; }
N0=$(ls $F/jobs | wc -l); R=$2; [ -d "$R" ] || R=$(ls -d $F/$2*)
setsid nice -n 10 taskset -c ${CPUS:-2-15} timeout 170 .venv-workbench/bin/python tools/replay_single_carton_record.py "$R" --config "$4" --frozen-scene --prewarm-workers --plan-cycle-entry --planning-deadline-s ${BUD:-90} --targets $3 --output "$O/$1" "${@:5}" > "$O/$1.log" 2>&1 & P=$!
while kill -0 $P 2>/dev/null; do sleep 1; [ "$(ls $F/jobs | wc -l)" = "$N0" ] || { kill -- -$P; echo "$1 STOPPED: field job started"; }; done; wait $P; echo "$1 rc=$?"
.venv-workbench/bin/python - "$O/$1" <<'PY'
import json,sys,glob,numpy as np
d=sys.argv[1]
try: r=json.load(open(d+'/replay-report.json')); s=r.get('plan_cycle_entry',{}); print('  ',s.get('outcome'),str(r.get('plan_cycle_entry_error',''))[:300])
except Exception as e: print('  no report',e)
for f in glob.glob(d+'/**/*layered-search.json',recursive=True):
    s=json.load(open(f)); print('  ',{k:round(v,1) for k,v in s['times'].items()}); [print('    ',c['slot'],c['axis'],c['face'],c['seals'],np.round(np.array(c['tcp'])[:3,3],3).tolist(),c.get('screen_reason'),c.get('result')) for c in s['candidates']]
PY
