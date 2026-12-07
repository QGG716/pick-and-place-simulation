#!/bin/bash
# Machine equivalence check, one command (round 4 task 1.3, user decision D12 2026-12-06): is a (new) field PC
# usable for the ECO65 planning and perception code? Steps, in order; the first failing step ends the check with
#   MACHINE_NOT_USABLE: <step>: <library / kernel / record that differs>
#  1 identity: CPU, performance / efficiency cores, threads, kernel, preemption; numpy / scipy against
#    configs/workbench/numeric_lock.txt (their bundled OpenBLAS and its core type are reported next to the reference)
#  2 every start-up self-test with every native switch on (libm710_kernels, tcp_fk, lane slices, libm710_perception)
#  3 native checks: m710_clearance_test optimized / reference, tools/check_eco65_single_carton_native.py
#  4 the reference records (configs/workbench/machine_reference_manifest.json; their inputs in outputs/machine_reference,
#    carried from the reference machine, never in git) replayed in deterministic mode and compared with the saved
#    reference plans: decisions identical, send points |dq| <= 1e-12 rad, times within 1e-9 s. Every record is replayed
#    alone (the cross-cycle inheritance store is removed before each one): seeds inherited from the record before it
#    move the IK solutions within their tolerance (queue G 2026-12-07)
# SAVE_REFERENCE=<commit>: on the reference machine, steps 1-4 the same, then the replays become the reference plans
#    (inputs kept in place) and the manifest instead of being compared (ends with REFERENCE_SAVED)
# No device, motion or valve; refuses to run while a field workbench UI runs.
# Settings (environment): PREFIX (install prefix, default install/moveit-dev19), BUILD (its build dir), PY, ROS_PY
# (interpreters; default: this checkout's, else the main checkout's .venv-workbench / .venv), CFG
# (deterministic offline configuration), MANIFEST, REF, OUT.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PREFIX="${PREFIX:-$ROOT/install/moveit-dev19}"
BUILD="${BUILD:-$ROOT/build/$(basename "$PREFIX")}"
# A measurement worktree has no virtual environments of its own: take them from the main checkout.
MAIN_ROOT="$(dirname "$(git -C "$ROOT" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || echo "$ROOT/.git")")"
venv() { for r in "$ROOT" "$MAIN_ROOT"; do [ -x "$r/$1/bin/python" ] && { echo "$r/$1/bin/python"; return; }; done; echo "$ROOT/$1/bin/python"; }
PY="${PY:-$(venv .venv-workbench)}"
ROS_PY="${ROS_PY:-$(venv .venv)}"
CFG="${CFG:-$ROOT/docs/evidence/20261206_round4/variants/single_carton.field_obsR_software_gap_20261207_r4_det.json}"
MANIFEST="${MANIFEST:-$ROOT/configs/workbench/machine_reference_manifest.json}"
REF="${REF:-$ROOT/outputs/machine_reference}"
OUT="${OUT:-$ROOT/outputs/machine_check/$(date +%Y%m%dT%H%M%S)}"
mkdir -p "$OUT"; cd "$ROOT" || exit 2
export M710_MOVEIT_INSTALL_PREFIX="$PREFIX" PYTHONPATH="$ROOT/src"
fail() { echo "MACHINE_NOT_USABLE: $1" | tee -a "$OUT/verdict.txt"; exit 1; }
last() { tail -1 "$1" 2>/dev/null; }
if pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -q .; then
  echo "a field workbench UI is running: stop it first (this check loads the planner and native workers)"; exit 2
fi
echo "machine check -> $OUT (prefix $PREFIX)"
"$PY" tools/machine_equivalence_check.py identity --output "$OUT/identity.json" --reference-manifest "$MANIFEST" > "$OUT/identity.log" 2>&1 \
  || fail "1 identity: $(last "$OUT/identity.log")"
"$PY" tools/machine_equivalence_check.py selftests --config "$CFG" --output "$OUT/selftests.json" > "$OUT/selftests.log" 2>&1 \
  || fail "2 start-up self-tests: $(last "$OUT/selftests.log")"
( set +u; source /opt/ros/humble/setup.bash || exit 12; set -u  # the ROS setup reads unset variables (AMENT_TRACE_SETUP_FILES)
  for mode in optimized reference; do
    timeout 3600 "$BUILD/m710_clearance_test" $mode > "$OUT/m710_clearance_test-$mode.log" 2>&1 || exit 10
  done
  PYTHONPATH="$ROOT/src" timeout 3600 "$ROS_PY" tools/check_eco65_single_carton_native.py \
    --output "$OUT/check_eco65_single_carton_native" > "$OUT/check_eco65_single_carton_native.log" 2>&1 || exit 11 )
case $? in 0) ;; 10) fail "3 native checks: m710_clearance_test ($BUILD)";; 11) fail "3 native checks: check_eco65_single_carton_native.py";;
  *) fail "3 native checks: ROS environment (/opt/ros/humble/setup.bash)";; esac
[ -f "$MANIFEST" ] || fail "4 reference: manifest $MANIFEST missing"
"$PY" - "$MANIFEST" > "$OUT/records.txt" <<'EOF'
import json, sys
for r in json.load(open(sys.argv[1]))['records']:
    print(r['record'], ' '.join(map(str, r.get('start_arm_override_deg') or [])))
EOF
while read -r rid start; do
  args=(); [ -n "$start" ] && args=(--start-arm-deg $start)
  [ -d "$REF/$rid" ] || fail "4 reference: inputs of $rid missing under $REF (copy outputs/machine_reference from the reference machine)"
  rm -rf -- "$OUT/replay/$rid"; mkdir -p "$OUT/replay"
  rm -f -- "$OUT/replay/cross-cycle-inheritance.json"   # each record alone: no IK seeds of the record replayed before it
  ECO65_TIMING=1 timeout 1800 "$PY" tools/replay_single_carton_record.py "$REF/$rid" --config "$CFG" --frozen-scene --plan-cycle-entry \
    --prewarm-workers "${args[@]}" --output "$OUT/replay/$rid" > "$OUT/replay/$rid.log" 2>&1 || fail "4 replay of $rid failed (see $OUT/replay/$rid.log)"
done < "$OUT/records.txt"
if [ -n "${SAVE_REFERENCE:-}" ]; then
  "$PY" tools/machine_equivalence_check.py save-reference --run "$OUT/replay" --records $(cut -d' ' -f1 "$OUT/records.txt") \
    --dest "$REF" --manifest "$MANIFEST" --config "${CFG#"$ROOT"/}" --prefix "install/$(basename "$PREFIX")" --commit "$SAVE_REFERENCE" \
    > "$OUT/save-reference.log" 2>&1 || fail "5 save reference: $(last "$OUT/save-reference.log")"
  echo "REFERENCE_SAVED" | tee -a "$OUT/verdict.txt"; exit 0
fi
"$PY" tools/machine_equivalence_check.py compare --reference "$REF" --manifest "$MANIFEST" --run "$OUT/replay" --output "$OUT/compare.json" \
  > "$OUT/compare.log" 2>&1 || fail "4 deterministic replays differ from the reference: $(last "$OUT/compare.log")"
echo "MACHINE_EQUIVALENT" | tee -a "$OUT/verdict.txt"
