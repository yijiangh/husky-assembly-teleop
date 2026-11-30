#!/bin/bash
# Copy a simulation's assembly run from the scratch Drive (~/husky_fake_lab/drive) onto the real Drive, so the lab can
# take its settings (Take settings in the Assembly tab). Run it yourself: it writes the real Drive, which syncs to
# everyone. It creates only the run's own folder, inside the process's existing runs/ folder there.
#
# Usage: copy_run.sh <process folder below the Drive root> <run>
#        copy_run.sh data_design_study/261120_ 20261123_114137
#
# A run.json without "environment" (written before runs said it) gets "environment": "sim" in the copy, so the lab
# never continues it as a real run.

set -euo pipefail
if [ $# -ne 2 ]; then
    sed -n 6,7p "$0" | sed 's/^# //' >&2
    exit 2
fi
process="$1"
run="$2"
FAKE_LAB_HOME="${FAKE_LAB_HOME:-$HOME/husky_fake_lab}"
source_run="$FAKE_LAB_HOME/drive/$process/runs/$run"

# The real Drive: $HUSKY_DRIVE_ROOT if set, else the Insync copy of the shared "2025-03 Husky Assembly" folder, as
# drive.sh finds it.
real="${HUSKY_DRIVE_ROOT:-}"
if [ -z "$real" ]; then
    for candidate in "$HOME"/Insync/*/"Google Drive - Shared with me/2025-03 Husky Assembly" \
                     "$HOME/Insync/2025-03 Husky Assembly"; do
        [ -d "$candidate" ] && real="$candidate" && break
    done
fi
target_runs="$real/$process/runs"

if [ ! -f "$source_run/run.json" ]; then
    echo "copy_run.sh: no run.json in $source_run" >&2
    exit 1
fi
if [ ! -f "$real/$process/process.json" ]; then
    echo "copy_run.sh: no $process/process.json under '$real'; set HUSKY_DRIVE_ROOT to your Drive folder" >&2
    exit 1
fi
if [ "$(cd "$real" && pwd)" = "$(cd "$FAKE_LAB_HOME/drive" && pwd)" ]; then
    echo "copy_run.sh: the scratch root is the real Drive; refusing" >&2
    exit 1
fi
if [ ! -d "$target_runs" ]; then
    echo "copy_run.sh: no runs/ folder in $real/$process: start a run there first, or make it in Drive" >&2
    exit 1
fi
if [ -e "$target_runs/$run" ]; then
    echo "copy_run.sh: $target_runs/$run exists already; refusing" >&2
    exit 1
fi
# ! Checked before anything is copied: a run marked real is not a simulation's.
python3 - "$source_run/run.json" <<'PY'
import json, sys
if json.load(open(sys.argv[1])).get("environment", "sim") != "sim":
    sys.exit(f"copy_run.sh: {sys.argv[1]} says it is a real run; copy it by hand if you mean to")
PY

cp -r "$source_run" "$target_runs/$run"
python3 - "$target_runs/$run/run.json" <<'PY'
import json, sys
path = sys.argv[1]
run = json.load(open(path))
if "environment" not in run:
    run["environment"] = "sim"
    with open(path, "w") as file:
        json.dump(run, file, indent=2)
        file.write("\n")
PY
echo "copy_run.sh: copied $run to $target_runs/$run (sim)"
