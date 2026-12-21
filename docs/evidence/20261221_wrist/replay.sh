#!/bin/bash
set -eu
here=$(realpath "$0")
cd "${REPLAY_ROOT:-$(dirname "$here")/../../..}"
export PYTHONPATH="$PWD/src:$PWD/tools" M710_MOVEIT_INSTALL_PREFIX="$(realpath install/moveit-dev24)"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-187} ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
A=/home/jd/eco65-field/20261221-6ef8dfe/outputs/single_carton
B=/home/jd/eco65-field/20261221-deb30df/outputs/single_carton
out=$1
cfg=$2
shift 2
export ROS_LOG_DIR="$out/roslogs"
mkdir -p "$ROS_LOG_DIR"
function replay_wrist_case() {
  local name=$1 src=$2 obs=$3 target=$4
  if test -e "$out/$name" || test -e "$out/$name.log"; then
    echo "Skipped $name, output exists" | tee -a "$out/errors.log" >&2
    return 0
  fi
  if ! grep -q "\"observation_id\": \"$obs-" "$src/observation.json"; then
    echo "Skipped $name, missing or mismatched capture $obs" | tee -a "$out/errors.log" >&2
    return 0
  fi
  echo "$(date +%T) $name"
  .venv/bin/python tools/replay_single_carton_record.py "$src" --config "$cfg" --frozen-scene --prewarm-workers --plan-cycle-entry --planning-deadline-s 90 --targets "$target" --output "$out/$name" "${@:5}" >"$out/$name.log" 2>&1 || tail -c 800 "$out/$name.log"
  .venv/bin/python - "$out/$name/replay-report.json" <<'PY' || echo "missing report $name"
import json,sys
r=json.load(open(sys.argv[1]))
s=r.get('plan_cycle_entry',{})
print(s.get('outcome'),s.get('permits_invalidated_before_return'),r.get('plan_cycle_entry_error','')[:200])
PY
}
for name in "${@:-all}"; do
  case "$name" in
    all) bash "$here" "$out" "$cfg" evening1 evening0 afternoon1 afternoon0 upper third third0 third1 ;;
    evening1) replay_wrist_case "$name" "$A/98ca5a9f626e4758bca2ecac4b44a348" 9c057210 1 ;;
    evening0) replay_wrist_case "$name" "$A/8039146c416046c4851e1ff684268f57" 22c584a3 0 ;;
    afternoon1) replay_wrist_case "$name" "$B/e8461be08b4f4322bc98704960649741" fb2de2fc 1 ;;
    afternoon0) replay_wrist_case "$name" "$B/7e34913e01674a4bab46d225a39cc8b6" 34f2a4c7 0 ;;
    predicted) replay_wrist_case "$name" "$A/d585e1f609e541ac967203203388e04a" f39cb1a3 1 --predict-taken 0 ;;
    fourth) replay_wrist_case "$name" "$A/0ae40a67547b44c88affce8ddf6ea3c1" 9d0e08e9 4 ;;
    fifth) replay_wrist_case "$name" "$A/1bebf2416f6346b3a24c794dd30bc9e3" 6efe0083 1,2,3 ;;
    upper) replay_wrist_case "$name" "$A/c6f2107f50704e0a91e1039c66fe80ff" e34b9d66 0 ;;
    third|third0|third1) t=${name#third}; replay_wrist_case "$name" "$A/d585e1f609e541ac967203203388e04a" f39cb1a3 "${t:-0,1}" ;;
    *) exit 2 ;;
  esac
done
