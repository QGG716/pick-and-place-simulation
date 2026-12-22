# usage: pair.sh <outname> <record> <target(s)> <config> <budget> ; stops itself when a field job starts
W="/home/jd/下载/code/eco65 pick and place/outputs/field-integration-20261221"; cd "$W"
F=/home/jd/eco65-field/20261222-8b4e498/outputs/single_carton; O="$W/outputs/field-candidate/pairs-20261222"; mkdir -p "$O"
export PYTHONPATH="$W/src:$W/tools" M710_MOVEIT_INSTALL_PREFIX="/home/jd/下载/code/eco65 pick and place/install/moveit-dev24" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${DOM:-153} OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR="$O/ros"
N0=$(ls $F/jobs | wc -l); R=$(ls -d $F/$2*); [ -e "$O/$1" ] && { echo "$1 exists"; exit; }
sed "s/complete-plan-NOT-EXECUTABLE.json')\$/complete-plan.json')/" docs/evidence/20261221_layered_field/check_pair.py > "$O/check_pair_field.py"
setsid nice -n 10 taskset -c ${CPUS:-2-15} timeout 170 .venv-workbench/bin/python "$O/check_pair_field.py" "$4" "$R" "$3" "$O/$1" $5 > "$O/$1.log" 2>&1 & P=$!
while kill -0 $P 2>/dev/null; do sleep 1; [ "$(ls $F/jobs | wc -l)" = "$N0" ] || { kill -- -$P; echo "$1 STOPPED: field job started"; }; done; wait $P; echo "$1 rc=$?"; tail -c 900 "$O/$1.log"; echo
