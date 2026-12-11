#!/bin/bash
# 30 s error watch of the birrt_sim monitor log: prints only failures, 5 min stalls and a dead monitor.
# Follows the newest log, so a restarted monitor is picked up.
STATE="$(dirname "$0")/.watch_state"; LOG=""; off=0; last=$(date +%s); warned=0
# A re-armed watch goes on where the last one stopped, so a stop between two armings is not missed.
[ -f "$STATE" ] && read LOG off < "$STATE"
while true; do
  sleep 30
  if ! pgrep -f "[v]iser_port:=8096" >/dev/null; then echo "MONITOR PROCESS GONE (log $(ls -t ~/husky_fake_lab_birrt/logs/monitor_*.log | head -1))"; sleep 90; continue; fi
  NEW=$(ls -t ~/husky_fake_lab_birrt/logs/monitor_*.log | head -1)
  if [ "$NEW" != "$LOG" ]; then LOG=$NEW; off=$(stat -c %s "$LOG"); last=$(date +%s); continue; fi
  size=$(stat -c %s "$LOG")
  new=$(tail -c +$((off+1)) "$LOG" | head -c $((size-off))); off=$size; echo "$LOG $off" > "$STATE"
  fails=$(printf '%s\n' "$new" | grep -E "God ends|Auto ends|SOFT STOP|Traceback|did NOT reach|protective|\[ERROR\]" \
    | grep -v -E "health/chips|\[ticks\]|waiting for Confirm|guide: confirmed|two-arm motion ended \(status 5\)|controller manager rejected the switch" | cut -c1-420 | head -5)
  [ -n "$fails" ] && echo "FAIL: $fails"
  if printf '%s\n' "$new" | grep -q -E "\[(assembly_guide|movement_exec|base_planner|arm_planner|motion_planner)|plan B[0-9]|arrived|sent to a200|tamp|remote:"; then last=$(date +%s); warned=0; fi
  idle=$(( $(date +%s) - last ))
  if [ $idle -ge 300 ] && [ $warned -eq 0 ]; then echo "STALL: no guide/planner/executor line for ${idle}s; last guide line: $(grep '\[assembly_guide\]' "$LOG" | tail -1 | cut -c1-300)"; warned=1; fi
done
