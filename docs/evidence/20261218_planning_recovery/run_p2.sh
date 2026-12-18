#!/bin/bash
# P2 timing (task section 6): the original 8 field tasks (replay.py TASKS, frozen scenes and the cross-cycle history of
# their own field run), modes base / cap2 / recover, ONE round per call (mode order alternates by round inside replay.py;
# call it with different OUTPUT dirs for rounds 1..3 and swap the mode order by MODES). Takes the shared timing lock for
# the whole call, never while the field UI runs.
# usage: [MODES="base cap2 recover"] run_p2.sh OUTPUT_DIR
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
CODE=$(cd "$HERE/../../.." && pwd)
OUT=$1; MODES=${MODES-base cap2 recover}
TIMING_LOCK=/home/jd/eco65-measure/timing.lock; NAME=codex-planning-20261218
ui() { pgrep -af "python (-u )?-m unloading_sim.workbench" | grep -v "single_carton.plan_process" | grep -v -- "--ui-smoke" | grep -q .; }
while true; do
  while ui; do sleep 30; done
  if [ -f "$TIMING_LOCK" ]; then
    read -r name other _ < "$TIMING_LOCK"
    if [ "$name" != "$NAME" ] && kill -0 "$other" 2>/dev/null; then sleep 20; continue; fi
  fi
  break
done
echo "$NAME $$ $(date '+%F %T')" > "$TIMING_LOCK"
trap '[ -f "$TIMING_LOCK" ] && read -r n _ < "$TIMING_LOCK" && [ "$n" = "$NAME" ] && rm -f -- "$TIMING_LOCK"' EXIT
uptime
cd "$CODE"
python3 "$HERE/replay.py" --code "$CODE" --baseline "$CODE/outputs/compare/base" --output "$OUT" --rounds 1 --modes $MODES
uptime
