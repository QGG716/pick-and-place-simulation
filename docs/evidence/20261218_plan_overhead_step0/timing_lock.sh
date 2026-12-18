#!/bin/bash
# Shared timing lock (agreed 2026-12-18 with the session "Codex task conflict check"): before a normal-mode timing replay,
# wait while /home/jd/eco65-measure/timing.lock names another session whose pid is alive; then write
# "<session> <pid> <start time>"; delete it afterwards. Deterministic / functional replays do not take it.
# usage: source timing_lock.sh; timing_lock_acquire PID; ...; timing_lock_release
TIMING_LOCK=/home/jd/eco65-measure/timing.lock; TIMING_LOCK_NAME=plan-overhead-20261218
timing_lock_acquire() {
  local pid=${1:-$$}
  while [ -f "$TIMING_LOCK" ]; do
    read -r name other _ < "$TIMING_LOCK"
    [ "$name" = "$TIMING_LOCK_NAME" ] && break
    kill -0 "$other" 2>/dev/null || break
    sleep 30
  done
  echo "$TIMING_LOCK_NAME $pid $(date '+%F %T')" > "$TIMING_LOCK"
}
timing_lock_release() {
  [ -f "$TIMING_LOCK" ] && read -r name _ < "$TIMING_LOCK" && [ "$name" = "$TIMING_LOCK_NAME" ] && rm -f -- "$TIMING_LOCK"
  return 0
}
