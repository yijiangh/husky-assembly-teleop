#!/bin/bash
# Fake lab: the monitor against the simulated robots, until Ctrl-C (press it once and wait for the final holds).
# Its terminal output is also saved to ~/husky_fake_lab/logs/monitor_<date>.log (tee ignores Ctrl-C, so the
# monitor's shutdown lines still reach it).
#
# Usage: monitor.sh [viser_port]    default $FAKE_LAB_PORT, else 8080 (the phone page is the port + 1)
#
# FAKE_LAB_REMOTE=<port> also starts the remote panel on that port of this PC, so a script can press the monitor's
# buttons (scripts/sim_remote.py); unset or 0 for none.
#
# ! Workaround for a bug, test only: compas_fab's stdout redirect closes stdout for a moment around every model it
#   loads; in the monitor, other threads open files at the same time, and the planner then fails with
#   "OSError(16, 'Device or resource busy')". compas_fab skips that redirect when pytest is imported, so this starts
#   the monitor with pytest imported. Side effect: PyBullet's own messages print in this terminal.
# * The measured lab obstacles (`obstacles`, data/lab/main.json) are loaded: the process's own Rhino obstacles count
#   in collision checks only while the process panel's "Rhino obstacles collide" box is ticked (off at start).

set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../lab_common.sh"
port="${1:-${FAKE_LAB_PORT:-8080}}"
FAKE_LAB_HOME="${FAKE_LAB_HOME:-$HOME/husky_fake_lab}"
mkdir -p "$FAKE_LAB_HOME/logs"
log="$FAKE_LAB_HOME/logs/monitor_$(date +%Y%m%d_%H%M%S).log"

# * In a clean environment (lab_common.sh): it exits with the monitor's exit status (pipefail; tee's is 0).
# shellcheck disable=SC2016  # expanded by the clean shell
lab_exec_clean --display FAKE_LAB_ "$here" '
    if [ ! -f "$HUSKY_DRIVE_ROOT/$FAKE_LAB_PROCESS/process.json" ]; then
        echo "fake lab: no process copy yet; run $0/drive.sh first" >&2
        exit 1
    fi
    # ! Out of any checkout: python -c imports from the current folder first (an old husky_assembly_teleop).
    cd "$FAKE_LAB_HOME"
    echo "fake lab: monitor on ROS domain $ROS_DOMAIN_ID (Zenoh router 127.0.0.1:$FAKE_LAB_ZENOH_PORT)," \
        "Drive root $HUSKY_DRIVE_ROOT"
    echo "fake lab: open http://localhost:$1 (phone page: port $(($1 + 1))); log: $2"
    lab_monitor -p process_directory:="$FAKE_LAB_PROCESS" -p drive_root:="$HUSKY_DRIVE_ROOT" \
        -p viser_port:="$1" -p remote_port:="${FAKE_LAB_REMOTE:-0}" 2>&1 | tee -i "$2"
' "$port" "$log"
