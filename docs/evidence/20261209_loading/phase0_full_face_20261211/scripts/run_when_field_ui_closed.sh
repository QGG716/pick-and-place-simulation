#!/bin/bash
# Runs the heavy native parts of p0f.py (arguments, default: scan wall; also refine, back, refine_back, wall_back;
# PART:MM adds --gap-side-mm MM, the diagnostic column gap) only while no workbench / field UI runs: since 2026-11-30 an
# offline replay next to the open field UI broke two real cycles, so heavy runs wait for the UI to close. Waits for the
# UI to close; if a UI starts while a part runs, that part is stopped at once and resumes after the UI closes again
# (scan.json keeps every finished point; an unfinished wall run starts over).
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
WT="$(cd "$HERE/../../../../.." && pwd)"          # worktree root
MAIN="$(cd "$WT/../.." && pwd)"                    # main checkout (venv, native prefix)
PY="$MAIN/.venv-workbench/bin/python"
LOG="$HERE/../logs"
mkdir -p "$LOG"
note() { echo "$(date '+%F %T') $*" >> "$LOG/runner.log"; }
ui() { pgrep -f 'unloading_sim\.workbench\.[a-z_]+\.ui|start-field\.sh|single_carton\.plan_process' >/dev/null; }

run_part() {
  local spec=$1 part=${1%%:*} pid extra=()
  [[ "$spec" == *:* ]] && extra=(--gap-side-mm "${spec#*:}")
  if ui; then note "waiting: a field / workbench UI is running"; fi
  while ui; do sleep 20; done
  note "start $spec"
  cd "$WT" || return 1
  setsid env ROS_DOMAIN_ID=57 M710_MOVEIT_INSTALL_PREFIX="$MAIN/install/moveit-dev20" PYTHONPATH="$WT/src" \
    nice -n 10 "$PY" "$HERE/p0f.py" --part "$part" "${extra[@]}" >> "$LOG/run_$part.log" 2>&1 &
  pid=$!
  while kill -0 "$pid" 2>/dev/null; do
    if ui; then
      kill -TERM -- "-$pid" 2>/dev/null; sleep 3; kill -KILL -- "-$pid" 2>/dev/null
      wait "$pid" 2>/dev/null
      note "stopped $spec: a UI started"
      return 2
    fi
    sleep 2
  done
  wait "$pid"; local rc=$?
  note "end $spec rc=$rc"
  return $rc
}

PARTS=("$@"); [ ${#PARTS[@]} -eq 0 ] && PARTS=(scan wall)
for part in "${PARTS[@]}"; do
  while true; do
    run_part "$part"; rc=$?
    [ "$rc" -eq 2 ] && continue
    break
  done
  if [ "$rc" -ne 0 ]; then note "failed $part rc=$rc"; exit "$rc"; fi
done
note "all done"
