"""
Report how a recorded movement was timed, next to how `retime` times its plan now: speed, limits, rests, grasp.

Reads a run's movement record (`runs/<run>/movements/<action>/<movement>.N.json`) and prints a few lines per timing;
`--out` also draws them, as a PNG file or into a folder. Reads only. Run with the venv and the workspace sourced:

    python3 scripts/timing_report.py <drive>/data_design_study/261120_/runs/<run>/movements/B35_J/B35_J_transfer.1.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

import numpy as np

from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.robot_interface.arm import JOINT_PATH_MAX_ACCELERATION
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.assembly_planning.movement import Routine
from husky_assembly_teleop.shared.execution.retime import RetimeError, retime
from husky_assembly_teleop.shared.execution.timing_report import draw, grasp_error, profile, summary

#: The repository's data folder, which robot URDFs are found under.
DATA = Path(__file__).resolve().parent.parent / "data"
#: The routines whose two arms hold one bar: the grasp is reported for them only.
HELD = (Routine.TRANSFER_HELD.value, Routine.INSERT.value)


def main(argv: Sequence[str] | None = None) -> None:
    """Profile the recorded command and the plan timed now; print both, draw them if asked."""
    parser = argparse.ArgumentParser(description=__doc__.strip().split("\n\n")[0])
    parser.add_argument("record", type=Path, help="a movement record")
    parser.add_argument("--out", type=Path, default=None, metavar="PNG_OR_FOLDER",
                        help="draw the timings: this PNG, or <movement>.timing.png in this folder")
    args = parser.parse_args(argv)

    record = json.loads(args.record.read_text())
    plan, command = record.get("plan") or {}, record.get("command") or {}
    if "arms" not in command:
        what = "a compliant part, its arms follow forces" if "settings" in command else "no arm path was sent"
        raise SystemExit(f"{args.record.name} ({record.get('routine')}): {what}; no timing to report")
    if args.out is not None and not (args.out.is_dir() or (args.out.suffix and args.out.parent.is_dir())):
        raise SystemExit(f"--out {args.out}: no such folder")
    held = record.get("routine") in HELD and {"left_ur_arm", "right_ur_arm"} <= set(command["arms"])
    urdf = robot_config_from_serial(record["serial"], DATA).model.urdf
    sent_names = [name for arm in command["arms"] for name in arm_joint_names(arm)]
    # * Records from before the timing kept its acceleration limit were timed for JOINT_PATH_MAX_ACCELERATION.
    assumed = "" if "acceleration" in command else ", limit assumed"
    sent = profile(np.hstack([command["positions"][arm] for arm in command["arms"]]),
                   np.hstack([command["velocities"][arm] for arm in command["arms"]]),
                   command["duration"], sent_names, urdf if held else None,
                   max_acceleration=command.get("acceleration", JOINT_PATH_MAX_ACCELERATION))
    timings = [(f"as sent{assumed}", sent)]
    print(f"{record['movement']} on {record['robot']} ({record.get('routine')}, "
          f"{len(plan.get('rows', []))} planned rows, {command['requested']:g} s asked)")
    if plan.get("rows"):
        names = list(plan["joint_names"])
        if held:
            print(f"  the plan's own rows keep the grasp within "
                  f"{grasp_error(urdf, names, np.asarray(plan['rows'], dtype=float))[0].max():.3f} mm")
        try:
            timed = retime(plan["rows"], command["requested"])
            timings.append(("timed now", profile(timed.positions, timed.velocities, timed.duration, names,
                                                 urdf if held else None, max_acceleration=timed.acceleration)))
        except RetimeError as error:
            print(f"  timed now: refused, {error}")
    for label, timing in timings:
        print(f"  {label}:")
        for line in summary(timing):
            print(f"    {line}")
    if args.out is not None:
        out = args.out / f"{args.record.stem}.timing.png" if args.out.is_dir() else args.out
        draw(timings, f"{record['movement']} on {record['robot']}", out)
        print(f"  drawn: {out.resolve()}")


if __name__ == "__main__":
    main()
