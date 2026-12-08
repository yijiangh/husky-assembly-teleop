#!/bin/bash
# Where the run is: actions marked done, the guide's last lines, liveness.
cd "$(dirname "$0")"
R=$(ls -td ~/husky_fake_lab_birrt/drive/data_design_study/261207_sides_and_move_fix/runs/*/ | head -1)
L=$(ls -t ~/husky_fake_lab_birrt/logs/monitor_*.log | head -1)
echo "now $(date +%H:%M:%S); monitor $(pgrep -f '[v]iser_port:=8096' >/dev/null && echo up || echo DOWN); log $(basename $L), last write $(date -r $L +%H:%M:%S)"
echo "marked done: $(grep -h -o "B[0-9]*_[A-Z]* marked done" $(find ~/husky_fake_lab_birrt/logs -name "monitor_*.log" -newermt "2026-12-08T01:45:00") | awk '{print $1}' | sort -u | wc -l) of 80; last: $(grep -h -o 'B[0-9]*_[A-Z]* marked done' $L | tail -1)"
grep -E "\[assembly_guide\]" $L | tail -${1:-4} | sed -E 's/^\[[A-Z]+\] \[([0-9]+)\.[0-9]+\] \[husky_monitor\]: /\1 /' | while read t rest; do echo "$(date -d @$t +%H:%M:%S) ${rest:0:230}"; done
