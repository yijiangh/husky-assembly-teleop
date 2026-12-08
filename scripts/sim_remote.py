#!/usr/bin/env python3
"""Press the monitor's buttons from a terminal, in a full simulation only: the client of the remote panel.

    python3 scripts/sim_remote.py list                    the controls shown: path, kind, value, greyed out or not
    python3 scripts/sim_remote.py list --all guide        also the hidden ones; only paths with "guide" in them
    python3 scripts/sim_remote.py text "Assembly guide"   the texts under a tab or folder
    python3 scripts/sim_remote.py press "Assembly guide / Go"
    python3 scripts/sim_remote.py press "Assembly guide / Mode" God      one button of a row
    python3 scripts/sim_remote.py set "Assembly guide / Settings / Park idle robots" false
                                                          the value as JSON (0.5, true, "[1, 2, 3]"), else as text

The monitor serves it only when started with `remote_port` (the fake lab: `FAKE_LAB_REMOTE=8098 scripts/fake_lab/
tmux.sh`), on this PC only, and refuses every press and set unless every robot, tool and the mocap relay is simulated
(`husky_assembly_teleop/ui/remote.py`). The port: --port, else FAKE_LAB_REMOTE, else 8098. A refusal prints why and
exits with 1; no monitor on the port exits with 2. A control whose path two share is named with --id (the listing's
last column with --all). Needs nothing but Python: no venv, no ROS.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import urllib.error
import urllib.parse
import urllib.request
from typing import Any

#: The port when neither --port nor FAKE_LAB_REMOTE names one.
DEFAULT_PORT = 8098
#: Seconds an answer may take: the monitor runs a press's callbacks before it answers.
TIMEOUT = 10.0


class Failed(Exception):
    """What went wrong, for the terminal, and the exit status that goes with it."""

    def __init__(self, message: str, status: int):
        """Keep the exit status with the message."""
        super().__init__(message)
        self.status = status


def ask(port: int, path: str, body: dict | None = None) -> Any:
    """One request to the remote panel: GET, or POST with `body`; the JSON answer.

    Raises:
        Failed: The monitor refused (status 1), or none answers on the port (status 2).
    """
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data,
                                     headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT) as answer:
            return json.loads(answer.read())
    except urllib.error.HTTPError as error:
        try:
            why = json.loads(error.read()).get("error", "")
        except ValueError:
            why = ""
        raise Failed(f"refused: {why or error}", 1) from error
    except OSError as error:  # URLError too: nothing listens, or no answer in time
        raise Failed(f"no remote panel on port {port} ({getattr(error, 'reason', error)}): was the monitor started "
                     f"with remote_port (the fake lab: FAKE_LAB_REMOTE={port})?", 2) from error


def table(controls: list[dict], everything: bool) -> str:
    """The controls as aligned columns: path, kind, value, disabled; with `everything` also hidden and the id."""
    rows = [("PATH", "KIND", "VALUE", "DISABLED") + (("HIDDEN", "ID") if everything else ())]
    for control in controls:
        value = "" if control["value"] is None else json.dumps(control["value"])
        if control["kind"] == "buttons":
            value = " | ".join(control["options"])
        elif control["options"] is not None:
            value += "  of " + ", ".join(control["options"])
        row = (control["path"], control["kind"], value, "disabled" if control["disabled"] else "")
        rows.append(row + (("" if control["shown"] else "hidden", control["id"]) if everything else ()))
    widths = [max(len(row[column]) for row in rows) for column in range(len(rows[0]))]
    return "\n".join("  ".join(cell.ljust(width) for cell, width in zip(row, widths)).rstrip() for row in rows)


def target(arguments: argparse.Namespace) -> dict:
    """The control a press or set names: by its id if given, else by its path."""
    if arguments.id:
        return {"id": arguments.id}
    if not arguments.path:
        raise Failed("name a control: its path from `list`, or --id", 1)
    return {"path": arguments.path}


def run(arguments: argparse.Namespace) -> str:
    """Do what was asked; the text to print.

    Raises:
        Failed: The monitor refused, or none answers.
    """
    port = arguments.port
    if arguments.command == "list":
        controls = ask(port, "/controls")
        wanted = arguments.filter.lower()
        return table([control for control in controls if (arguments.all or control["shown"])
                      and wanted in control["path"].lower()], arguments.all)
    if arguments.command == "text":
        return ask(port, "/text?" + urllib.parse.urlencode({"path": arguments.prefix}))["text"]
    if arguments.command == "press":
        # * With --id no path is needed: the one word after it is then the option.
        option = arguments.path if arguments.id and arguments.option is None else arguments.option
        body = target(arguments) | ({} if option is None else {"value": option})
        return "pressed " + ask(port, "/press", body)["path"] + (f": {option}" if option else "")
    try:
        value = json.loads(arguments.value)
    except ValueError:
        value = arguments.value
    return "set " + ask(port, "/set", target(arguments) | {"value": value})["path"] + f" = {json.dumps(value)}"


def parser() -> argparse.ArgumentParser:
    """The command line."""
    top = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    top.add_argument("--port", type=int, default=int(os.environ.get("FAKE_LAB_REMOTE") or DEFAULT_PORT),
                     help="the monitor's remote_port (default: $FAKE_LAB_REMOTE, else %(default)s)")
    commands = top.add_subparsers(dest="command", required=True)
    listing = commands.add_parser("list", help="the controls: path, kind, value, disabled")
    listing.add_argument("--all", action="store_true", help="also the hidden ones, and each one's id")
    listing.add_argument("filter", nargs="?", default="", help="only paths with this in them, any case")
    text = commands.add_parser("text", help="the texts under a tab or folder")
    text.add_argument("prefix", nargs="?", default="", help="the start of a path; everything by default")
    press = commands.add_parser("press", help="press a button")
    press.add_argument("path", nargs="?", help='as listed: "Assembly guide / Go"')
    press.add_argument("option", nargs="?", help="the button of a row of buttons")
    change = commands.add_parser("set", help="set a slider, number, box, list or text")
    change.add_argument("path", nargs="?", help="as listed")
    change.add_argument("value", help="JSON (0.5, true, [1, 2, 3]), else taken as text")
    for command in (press, change):
        command.add_argument("--id", help="the control's id (list --all), where two share a path")
    return top


def main(argv: list[str] | None = None) -> int:
    """Run one command; the exit status."""
    try:
        print(run(parser().parse_args(argv)))
    except Failed as failed:
        print(failed, file=sys.stderr)
        return failed.status
    return 0


if __name__ == "__main__":
    sys.exit(main())
