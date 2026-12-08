"""The remote panel on a real viser server: what it lists, what a press and a set do, and what it refuses."""

from __future__ import annotations

import asyncio
import json
import os
import sys
import threading
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace

import pytest
import viser

from husky_assembly_teleop.plugin_api.context import PluginContext
from husky_assembly_teleop.ui.remote import REMOTE_CLIENT_ID, Refused, RemoteGui, RemoteServer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))

import sim_remote  # noqa: E402

#: Throwaway ports, two per parallel worker (pytest-xdist): the viser server's, then the remote panel's.
VISER_PORT = 8190 + 2 * int(os.environ.get("PYTEST_XDIST_WORKER", "gw0").removeprefix("gw"))
REMOTE_PORT = VISER_PORT + 1
#: Seconds a callback on viser's thread pool gets to run.
SOON = 2.0


@pytest.fixture
def server():
    """A viser server nobody looks at, stopped after the test."""
    server = viser.ViserServer(port=VISER_PORT, verbose=False)
    yield server
    server.stop()


def _panel(server: viser.ViserServer) -> SimpleNamespace:
    """A page like the monitor's: a button on top, a folder, a nameless folder, and a panel of tabs with tabs in it."""
    gui = server.gui
    made = SimpleNamespace(stop=gui.add_button("Stop all"))
    with gui.add_folder("Robot"):
        made.speed = gui.add_slider("Speed", min=0.0, max=1.0, step=0.1, initial_value=0.5)
        with gui.add_folder(None):
            made.live = gui.add_checkbox("Live", False)
            gui.add_markdown("**Alice** is *parked*")
            gui.add_html("<style>.chip { color: red; }</style><div>base <b>ok</b></div><div>3 &lt; 4</div>")
    made.panel = gui.add_panel(visible=True)
    with made.panel.add_tab("Plan"):
        gui.add_markdown("Plan first")
        group = gui.add_tab_group()
        with group.add_tab("Arm"):
            made.mode = gui.add_button_group("Mode", ["Off", "Auto", "God"])
            made.target = gui.add_vector3("Target", (1.0, 2.0, 3.0))
            made.bar = gui.add_dropdown("Bar", ["B20", "B21"])
            made.tries = gui.add_number("Tries", 3, min=1, max=5)
            made.note = gui.add_text("Note", "none")
            made.go = gui.add_button("Go")
        with group.add_tab("Base"):
            made.base_go = gui.add_button("Go")
    return made


def _listed(remote: RemoteGui) -> dict:
    return {control.path: control for control in remote.controls()}


def test_every_input_is_listed_by_its_path_through_tabs_and_folders(server):
    """Top to bottom: the main panel, then the panels' tabs; a folder without a label adds nothing to the path."""
    _panel(server)
    listed = RemoteGui(server, lambda: "").controls()
    assert [control.path for control in listed] == [
        "Stop all", "Robot / Speed", "Robot / Live", "Plan / Arm / Mode", "Plan / Arm / Target", "Plan / Arm / Bar",
        "Plan / Arm / Tries", "Plan / Arm / Note", "Plan / Arm / Go", "Plan / Base / Go"]
    by_path = {control.path: control for control in listed}
    assert [control.kind for control in listed] == [
        "button", "slider", "checkbox", "buttons", "vector3", "dropdown", "number", "text", "button", "button"]
    assert by_path["Stop all"].value is None and by_path["Robot / Speed"].value == 0.5
    assert by_path["Robot / Speed"].range == (0.0, 1.0, 0.1)
    assert by_path["Plan / Arm / Mode"].options == ("Off", "Auto", "God")
    assert by_path["Plan / Arm / Bar"].options == ("B20", "B21") and by_path["Plan / Arm / Bar"].value == "B20"
    assert all(control.shown and not control.disabled for control in listed)
    json.dumps([control.as_dict() for control in listed])


def test_hidden_and_disabled_show_in_the_listing_also_through_what_holds_them(server):
    """A control in a hidden folder or a hidden panel is not shown; a removed one is gone."""
    made = _panel(server)
    with server.gui.add_folder("Debug", visible=False):
        server.gui.add_button("Dump")
    made.go.disabled = True
    made.live.visible = False
    remote = RemoteGui(server, lambda: "")
    listed = _listed(remote)
    assert not listed["Debug / Dump"].shown and not listed["Robot / Live"].shown
    assert listed["Plan / Arm / Go"].disabled and listed["Plan / Arm / Go"].shown
    made.panel.visible = False
    assert not _listed(remote)["Plan / Arm / Mode"].shown
    made.stop.remove()
    assert "Stop all" not in _listed(remote)


def test_a_press_runs_the_callbacks_as_an_operators(server):
    """A plain and an async callback both run, with a client that is not None and the handle as the target."""
    made, seen, ran = _panel(server), [], threading.Event()

    def plain(event: viser.GuiEvent) -> None:
        seen.append(("plain", event.client is not None, event.client_id, event.target))
        ran.set()

    async def on_loop(event: viser.GuiEvent) -> None:
        seen.append(("async", event.client is not None, event.client_id, event.target))

    made.stop.on_click(on_loop)
    made.stop.on_click(plain)
    control = RemoteGui(server, lambda: "").press("Stop all")
    assert control.path == "Stop all" and ran.wait(SOON)
    assert sorted(seen, key=lambda entry: entry[0]) == [
        ("async", True, REMOTE_CLIENT_ID, made.stop), ("plain", True, REMOTE_CLIENT_ID, made.stop)]


def test_a_row_of_buttons_gets_the_option_pressed(server):
    """The option is the row's value when its callback runs; the same option again is a press again."""
    made, seen = _panel(server), []

    async def clicked(event: viser.GuiEvent) -> None:
        seen.append(event.target.value)

    made.mode.on_click(clicked)
    remote = RemoteGui(server, lambda: "")
    remote.press("Plan / Arm / Mode", "God")
    remote.press("Plan / Arm / Mode", "God")
    remote.press("Plan / Arm / Mode", "Off")
    assert seen == ["God", "God", "Off"]
    for option in ("Fast", None):
        with pytest.raises(Refused, match="has the options"):
            remote.press("Plan / Arm / Mode", option)
    assert seen == ["God", "God", "Off"]


def test_a_set_casts_to_the_kind_of_value_held_and_calls_back_once_per_change(server):
    """A whole number for a slider becomes a float, a list a tuple; the same value again calls nothing."""
    made, seen = _panel(server), []

    async def changed(event: viser.GuiEvent) -> None:
        seen.append((event.target.value, event.client is not None))

    for handle in (made.speed, made.target, made.bar, made.tries, made.note, made.live):
        handle.on_update(changed)
    remote = RemoteGui(server, lambda: "")
    remote.set(1, "Robot / Speed")
    remote.set(1.0, "Robot / Speed")
    remote.set([4, 5, 6], "Plan / Arm / Target")
    remote.set("B21", "Plan / Arm / Bar")
    remote.set(4.0, "Plan / Arm / Tries")
    remote.set("left arm first", "Plan / Arm / Note")
    remote.set(True, "Robot / Live")
    assert seen == [(1.0, True), ((4.0, 5.0, 6.0), True), ("B21", True), (4, True), ("left arm first", True),
                    (True, True)]
    assert type(made.speed.value) is float and type(made.tries.value) is int
    assert made.target.value == (4.0, 5.0, 6.0) and made.bar.value == "B21" and made.live.value is True


@pytest.mark.parametrize("path, value, why", [
    ("Robot / Speed", 1.5, "takes 0.0 to 1.0"),
    ("Robot / Speed", "fast", "not a number"),
    ("Robot / Speed", True, "not a number"),
    ("Plan / Arm / Tries", 0, "takes 1 to 5"),
    ("Plan / Arm / Tries", 2.5, "not a whole number"),
    ("Plan / Arm / Bar", "B99", "has the options"),
    ("Plan / Arm / Target", [1, 2], "not a list of 3"),
    ("Robot / Live", "true", "not true or false"),
    ("Stop all", True, "is a button: press it"),
    ("Plan / Arm / Mode", "God", "is a button: press it"),
    ("Plan / Arm / Nothing", 1, "no control"),
])
def test_a_value_the_control_cannot_take_is_refused_and_changes_nothing(server, path, value, why):
    """Out of range, the wrong kind, an unknown option, a button, no such control."""
    made = _panel(server)
    before = (made.speed.value, made.tries.value, made.bar.value, made.target.value, made.live.value)
    with pytest.raises(Refused, match=why):
        RemoteGui(server, lambda: "").set(value, path)
    assert (made.speed.value, made.tries.value, made.bar.value, made.target.value, made.live.value) == before


def test_hidden_disabled_and_ambiguous_are_refused(server):
    """As the page: nothing hidden or greyed out is pressed. Two of one path: by id, or the one shown."""
    made, pressed = _panel(server), []
    twin = server.gui.add_button("Stop all")

    async def clicked(event: viser.GuiEvent) -> None:
        pressed.append(event.target)

    for handle in (made.stop, twin, made.go, made.speed):
        handle.on_click(clicked) if handle is not made.speed else handle.on_update(clicked)
    remote = RemoteGui(server, lambda: "")
    with pytest.raises(Refused, match="2 controls are named 'Stop all'") as refusal:
        remote.press("Stop all")
    assert made.stop._impl.uuid in str(refusal.value) and twin._impl.uuid in str(refusal.value)
    remote.press(id=twin._impl.uuid)
    assert pressed == [twin]
    twin.visible = False
    remote.press("Stop all")
    assert pressed == [twin, made.stop], "of two with one path, the one shown is meant"
    with pytest.raises(Refused, match="is hidden"):
        remote.press(id=twin._impl.uuid)
    made.go.disabled = True
    with pytest.raises(Refused, match="'Plan / Arm / Go' is disabled"):
        remote.press("Plan / Arm / Go")
    made.speed.visible = False
    with pytest.raises(Refused, match="is hidden"):
        remote.set(0.1, "Robot / Speed")
    with pytest.raises(Refused, match="is a slider: set it"):
        made.speed.visible = True
        remote.press("Robot / Speed")
    assert pressed == [twin, made.stop] and made.speed.value == 0.5


def test_a_closed_gate_refuses_press_and_set_but_still_lists(server):
    """Not everything simulated: nothing is pressed or set, with why; the listing and the texts still answer."""
    made, pressed, problem = _panel(server), [], ["a200-0804's base is real"]

    async def clicked(event: viser.GuiEvent) -> None:
        pressed.append(event.target)

    made.stop.on_click(clicked)
    remote = RemoteGui(server, lambda: problem[0])
    with pytest.raises(Refused, match="only in a full simulation: a200-0804's base is real"):
        remote.press("Stop all")
    with pytest.raises(Refused, match="only in a full simulation"):
        remote.set(0.2, "Robot / Speed")
    assert not pressed and made.speed.value == 0.5
    assert len(remote.controls()) == 10 and "Alice" in remote.text()
    problem[0] = ""
    remote.press("Stop all")
    assert pressed == [made.stop], "the gate is asked at every press"


def test_text_is_the_words_on_the_page(server):
    """Markdown as written, HTML without its tags and style blocks, top to bottom; a prefix picks a tab or folder."""
    made = _panel(server)
    remote = RemoteGui(server, lambda: "")
    assert remote.text() == "**Alice** is *parked*\nbase ok\n3 < 4\nPlan first"
    assert remote.text("Plan") == "Plan first" and remote.text("Robot").startswith("**Alice**")
    assert remote.text("Nothing") == ""
    made.panel.visible = False
    assert "Plan first" not in remote.text()


def test_a_deferred_callback_takes_the_remote_press_as_the_operators(server):
    """`ctx.defer` logs it and `operator_only` lets it through; the plugin's own write stays the plugin's."""
    made, logged, seen = _panel(server), [], []
    monitor = SimpleNamespace(log_info=lambda message, source: logged.append(message))
    ctx = PluginContext("p", monitor, view=None, scene=None, kinematics=None)
    ctx.now = lambda: 10.0
    made.go.on_click(ctx.defer("go", lambda: seen.append("go"), operator_only=True))
    made.mode.on_click(ctx.defer_value("mode", seen.append))
    made.speed.on_update(ctx.defer_value("speed", seen.append, operator_only=True))
    remote = RemoteGui(server, lambda: "")
    remote.press("Plan / Arm / Go")
    remote.press("Plan / Arm / Mode", "Auto")
    remote.set(0.8, "Robot / Speed")
    labels = []
    while not ctx._intents.empty():
        intent = ctx._intents.get_nowait()
        labels.append(intent.label)
        intent.run()
    assert labels == ["go", "mode", "speed"] and seen == ["go", "Auto", 0.8]
    assert logged == ["operator: go", "operator: mode: 'Auto'"]

    made.speed.value = 0.3  # the plugin's own write: viser calls back on its loop, without a client
    asyncio.run_coroutine_threadsafe(asyncio.sleep(0), server.gui._event_loop).result(SOON)
    assert ctx._intents.empty(), "operator_only drops the plugin's own write"


def _ask(port: int, path: str, body: dict | None = None) -> tuple[int, object]:
    """One request to the remote panel: the status and the JSON answer, also of a refusal."""
    data = None if body is None else json.dumps(body).encode()
    try:
        with urllib.request.urlopen(urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data),
                                    timeout=SOON) as answer:
            return answer.status, json.loads(answer.read())
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read())


def test_over_http_end_to_end(server):
    """GET lists and reads, POST presses and sets, a refusal is a 409 with why; each press and set is logged."""
    made, pressed, logged = _panel(server), [], []

    async def clicked(event: viser.GuiEvent) -> None:
        pressed.append(event.target.value)

    made.go.on_click(clicked)
    made.mode.on_click(clicked)
    port = REMOTE_PORT
    remote = RemoteServer(RemoteGui(server, lambda: ""), port, logged.append)
    try:
        status, controls = _ask(port, "/controls")
        assert status == 200 and controls[1] == {
            "path": "Robot / Speed", "id": made.speed._impl.uuid, "kind": "slider", "value": 0.5, "shown": True,
            "disabled": False, "options": None, "range": [0.0, 1.0, 0.1], "hint": None}
        assert _ask(port, "/text?path=Plan") == (200, {"text": "Plan first"})
        assert _ask(port, "/press", {"path": "Plan / Arm / Go"}) == (200, {"ok": True, "path": "Plan / Arm / Go"})
        assert _ask(port, "/press", {"path": "Plan / Arm / Mode", "value": "God"})[0] == 200
        assert _ask(port, "/press", {"id": made.go._impl.uuid})[0] == 200
        assert _ask(port, "/set", {"path": "Robot / Speed", "value": 1}) == (200, {"ok": True, "path": "Robot / Speed"})
        assert pressed == [True, "God", True] and made.speed.value == 1.0
        assert logged == ["remote: press 'Plan / Arm / Go'", "remote: press 'Plan / Arm / Mode' = 'God'",
                          "remote: press 'Plan / Arm / Go'", "remote: set 'Robot / Speed' = 1"]

        status, answer = _ask(port, "/set", {"path": "Robot / Speed", "value": 7})
        assert status == 409 and answer == {"ok": False, "error": "'Robot / Speed' takes 0.0 to 1.0, not 7.0"}
        assert _ask(port, "/press", {"path": "Nothing"})[0] == 409
        assert _ask(port, "/set", {"path": "Robot / Speed"})[0] == 400, "a set without a value"
        assert _ask(port, "/nothing")[0] == 404 and _ask(port, "/nothing", {})[0] == 404
        assert len(logged) == 4 and made.speed.value == 1.0

        with pytest.raises(OSError):
            RemoteServer(RemoteGui(server, lambda: ""), port, logged.append)
    finally:
        remote.stop()
    with pytest.raises(urllib.error.URLError):
        _ask(port, "/controls")


def test_the_client_lists_presses_and_sets_and_fails_on_a_refusal(server, capsys):
    """`scripts/sim_remote.py`: the shown controls as a table, a press and a set done, 1 with why on a refusal."""
    made, pressed = _panel(server), []

    async def clicked(event: viser.GuiEvent) -> None:
        pressed.append(event.target.value)

    made.mode.on_click(clicked)
    made.live.visible = False
    remote, port = RemoteServer(RemoteGui(server, lambda: ""), REMOTE_PORT, lambda _line: None), str(REMOTE_PORT)

    def client(*arguments: str) -> tuple[int, str, str]:
        status = sim_remote.main(["--port", port, *arguments])
        printed = capsys.readouterr()
        return status, printed.out, printed.err

    try:
        status, out, _err = client("list")
        lines = out.splitlines()
        assert status == 0 and lines[0].split() == ["PATH", "KIND", "VALUE", "DISABLED"] and len(lines) == 10
        assert lines[2].split() == ["Robot", "/", "Speed", "slider", "0.5"] and "Robot / Live" not in out
        assert "Plan / Arm / Mode    buttons   Off | Auto | God" in out
        status, out, _err = client("list", "--all", "robot")
        assert status == 0 and len(out.splitlines()) == 3 and "hidden" in out and made.live._impl.uuid in out
        assert client("text", "Plan") == (0, "Plan first\n", "")

        assert client("press", "Plan / Arm / Mode", "God") == (0, "pressed Plan / Arm / Mode: God\n", "")
        assert client("press", "--id", made.mode._impl.uuid, "Off") == (0, "pressed Plan / Arm / Mode: Off\n", "")
        assert client("set", "Robot / Speed", "1") == (0, "set Robot / Speed = 1\n", "")
        assert client("set", "Plan / Arm / Target", "[4, 5, 6]")[0] == 0
        assert client("set", "Plan / Arm / Note", "left arm first")[0] == 0
        assert pressed == ["God", "Off"] and made.speed.value == 1.0 and made.target.value == (4.0, 5.0, 6.0)
        assert made.note.value == "left arm first"

        assert client("set", "Robot / Speed", "7") == (1, "", "refused: 'Robot / Speed' takes 0.0 to 1.0, not 7.0\n")
        assert client("press", "Robot / Live")[0] == 1
    finally:
        remote.stop()
    status, _out, err = client("list")
    assert status == 2 and f"no remote panel on port {port}" in err
