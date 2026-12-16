"""
The side panel driven without a browser, in a full simulation only: list every control, press any button, set any value.

For a test that runs the monitor by itself (a script or Claude overseeing a simulated run). Off unless the monitor is
started with `remote_port`; it listens on this PC only (127.0.0.1) and every press or set is refused unless `gate`
says everything is simulated (`WorldState.simulation_problem`, the Assembly guide's God gate).

- A press or a set goes the way a browser's does: the handle's state changes, the other pages are told, and its
  callbacks run with a client that is not None, so the monitor takes it as the operator's (`ctx.defer` logs it, second
  presses count). ! It runs on viser's own event loop: nothing here queues a message from another thread.
- A control is named by its path: the labels of the tabs and folders it is in, then its own, joined by " / "
  ("Assembly guide / Mode"), or by its `id` from the listing where two share a path.
- A hidden or disabled control is refused, as the page would. A control in a tab that is not the open one is not
  hidden: no tab has to be opened first.

HTTP, JSON bodies and answers (`scripts/sim_remote.py` is a client):

    GET  /controls            every control: path, id, kind, value, options or range, shown, disabled
    GET  /text?path=<prefix>  the texts (Markdown, HTML without its tags) under a tab or folder, top to bottom
    POST /press  {"path": ..., "value": ...}   a button; `value` names the option of a row of buttons
    POST /set    {"path": ..., "value": ...}   a slider, number, box, list or text

! Reads viser's private state (`_impl`, `_children`, its lists of panels and dialogs; viser 1.1.1):
  `test/ui/test_remote.py` runs it on a real server.
"""

from __future__ import annotations

import asyncio
import html
import inspect
import json
import re
import threading
import time
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse

import viser
from viser._gui_handles import GuiEvent
from viser._threadpool_exceptions import print_threadpool_errors

SEPARATOR = " / "
#: The client id a remote press carries: no page has it, so every page is told of the change.
REMOTE_CLIENT_ID = -1
#: Seconds a press or set waits for viser's loop to run it.
APPLY_TIMEOUT = 5.0
HOST = "127.0.0.1"


class RemoteClient:
    """Stands in for the page a press came from: not None, so the monitor takes the press as the operator's."""

    client_id = REMOTE_CLIENT_ID


class Refused(Exception):
    """A press or set that was not done, with why, for the caller."""


@dataclass(frozen=True)
class Control:
    """One input of the side panel, as listed.

    Attributes:
        path: The labels of its tabs and folders, then its own, joined by SEPARATOR.
        id: viser's id of it, for a path two controls share.
        kind: "button", "buttons" (a row, one option per press), "slider", "number", "checkbox", "dropdown", "text", ...
        value: Its value now; None for a button.
        shown: Whether it and everything it is in are visible.
        disabled: Whether the page greys it out.
        options: The options of a row of buttons or a list.
        range: (min, max, step) of a slider or number, None where open.
        hint: Its tooltip.
    """

    path: str
    id: str
    kind: str
    value: Any
    shown: bool
    disabled: bool
    options: tuple[str, ...] | None
    range: tuple[float | None, float | None, float | None] | None
    hint: str | None

    def as_dict(self) -> dict[str, Any]:
        """Every attribute by name, for a JSON answer."""
        return {"path": self.path, "id": self.id, "kind": self.kind, "value": self.value, "shown": self.shown,
                "disabled": self.disabled, "options": self.options, "range": self.range, "hint": self.hint}


def _kind(handle: Any) -> str:
    name = type(handle).__name__.removeprefix("Gui").removesuffix("Handle").lower()
    return {"buttongroup": "buttons"}.get(name, name)


def _plain(text: str) -> str:
    """HTML or Markdown as the words on the page: no style or script blocks, no tags."""
    text = re.sub(r"<(style|script)\b.*?</\1>", "", text, flags=re.S | re.I)
    text = re.sub(r"<(br|/div|/p|/li|/tr)\b[^>]*>", "\n", text, flags=re.I)
    text = html.unescape(re.sub(r"<[^>]+>", " ", text))
    lines = (re.sub(r"[ \t]+", " ", line).strip() for line in text.splitlines())
    return "\n".join(line for line in lines if line)


def _cast(value: Any, current: Any) -> Any:
    """`value` as the kind of value `current` is, as viser casts what a page sends (a list to a tuple, 1 to 1.0).

    Raises:
        TypeError, ValueError: It is not one: a word for a number, a number for a box, a list of another length.
    """
    if isinstance(current, bool):
        if not isinstance(value, bool):
            raise TypeError(f"{value!r} is not true or false")
        return value
    if isinstance(current, tuple):
        if isinstance(value, str) or len(value) != len(current):
            raise TypeError(f"{value!r} is not a list of {len(current)}")
        return tuple(type(old)(new) for old, new in zip(current, value))
    if isinstance(current, (int, float)) and isinstance(value, (str, bool)):
        raise TypeError(f"{value!r} is not a number")
    if isinstance(current, int) and value != int(value):
        raise TypeError(f"{value!r} is not a whole number")
    return type(current)(value)


def _within(value: Any, low: Any, high: Any) -> bool:
    """Whether every number of `value` is within the limits; each limit one number, one per number, or None."""
    numbers = value if isinstance(value, tuple) else (value,)
    for index, number in enumerate(numbers):
        if isinstance(number, bool) or not isinstance(number, (int, float)):
            continue
        lowest, highest = (limit[index] if isinstance(limit, (tuple, list)) else limit for limit in (low, high))
        if (lowest is not None and number < lowest) or (highest is not None and number > highest):
            return False
    return True


class RemoteGui:
    """The side panel of one viser server, listed and operated from this process."""

    def __init__(self, server: viser.ViserServer, gate: Callable[[], str]):
        """Nothing is read until asked.

        Args:
            server: The desktop page's server.
            gate: Why nothing may be pressed now; "" when everything is simulated.
        """
        self._gui = server.gui
        self._gate = gate

    def _walk(self):
        """Every element of the page, top to bottom: (labels of its tabs and folders, shown, handle).

        The main panel first, then each panel of tabs (the monitor's side panels and windows), then open dialogs.
        """
        def children(container: Any, labels: tuple[str, ...], shown: bool):
            ordered = sorted(container._children.values(), key=lambda child: getattr(child, "order", 0.0))
            for child in ordered:
                visible = shown and bool(getattr(child, "visible", True))
                if hasattr(child, "_tab_handles"):
                    for tab in child._tab_handles:
                        yield from children(tab, (*labels, tab._label), visible)
                    continue
                yield labels, visible, child
                if hasattr(child, "_children"):
                    label = getattr(child, "label", None)
                    yield from children(child, (*labels, label) if label else labels, visible)

        gui = self._gui
        yield from children(gui._container_handle_from_uuid["root"], (), True)
        for panel in list(gui._panel_handle_from_uuid.values()):
            for tab in panel._tab_handles:
                yield from children(tab, (tab._label,), bool(panel.visible))
        for modal in list(gui._modal_handle_from_uuid.values()):
            yield from children(modal, (), True)

    def controls(self) -> list[Control]:
        """Every input of the page, top to bottom."""
        inputs = self._gui._gui_input_handle_from_uuid
        found = []
        for labels, shown, handle in self._walk():
            state = getattr(handle, "_impl", None)
            # * Inputs only: a folder or a group of tabs has a state too, without a value to set.
            #   A progress bar is listed without a label: it has none.
            if state is None or inputs.get(state.uuid) is not handle or state.removed:
                continue
            props = state.props
            options = getattr(props, "options", None)
            limits = tuple(getattr(props, name, None) for name in ("min", "max", "step"))
            found.append(Control(
                path=SEPARATOR.join((*labels, getattr(props, "label", None) or "")), id=state.uuid, kind=_kind(handle),
                value=None if state.is_button and options is None else state.value, shown=shown,
                disabled=bool(getattr(props, "disabled", False)),
                options=tuple(options) if options is not None else None,
                range=limits if any(limit is not None for limit in limits) else None,
                hint=getattr(props, "hint", None)))
        return found

    def text(self, prefix: str = "") -> str:
        """The texts under the tabs and folders whose path starts with `prefix`, as shown, top to bottom."""
        parts = []
        for labels, shown, handle in self._walk():
            # * A Markdown element's `content` is what its author wrote (the page gets it compiled); an HTML one's is
            #   its HTML; an image's is bytes, skipped.
            content = getattr(handle, "content", None)
            if shown and isinstance(content, str) and SEPARATOR.join(labels).startswith(prefix):
                if plain := _plain(content):
                    parts.append(plain)
        return "\n".join(parts)

    def _find(self, path: str | None, id: str | None) -> tuple[Control, Any]:
        handles = self._gui._gui_input_handle_from_uuid
        listed = self.controls()
        matches = [control for control in listed if (control.id == id if id else control.path == path)]
        if len(matches) > 1:
            matches = [control for control in matches if control.shown] or matches
        if not matches:
            raise Refused(f"no control {id or path!r}; GET /controls lists them")
        if len(matches) > 1:
            raise Refused(f"{len(matches)} controls are named {path!r}: name one by its id: "
                          + ", ".join(control.id for control in matches))
        control = matches[0]
        if control.kind == "uploadbutton":
            raise Refused(f"{control.path!r} takes a file: not from here")
        if not control.shown:
            raise Refused(f"{control.path!r} is hidden")
        if control.disabled:
            raise Refused(f"{control.path!r} is disabled")
        return control, handles[control.id]

    def press(self, path: str | None = None, value: str | None = None, id: str | None = None) -> Control:
        """Press a button, or the option `value` of a row of buttons.

        Raises:
            Refused: Not everything is simulated, no such button, hidden, disabled, or no such option.
        """
        self._gated()
        control, handle = self._find(path, id)
        if control.kind not in ("button", "buttons"):
            raise Refused(f"{control.path!r} is a {control.kind}: set it")
        if control.kind == "buttons" and value not in (control.options or ()):
            raise Refused(f"{control.path!r} has the options {list(control.options or ())}, not {value!r}")
        self._apply(handle, value if control.kind == "buttons" else True)
        return control

    def set(self, value: Any, path: str | None = None, id: str | None = None) -> Control:
        """Set a slider, number, box, list or text to `value`, cast to the kind of value it holds.

        Raises:
            Refused: Not everything is simulated, no such control, hidden, disabled, or a value it cannot take.
        """
        self._gated()
        control, handle = self._find(path, id)
        if control.kind in ("button", "buttons"):
            raise Refused(f"{control.path!r} is a button: press it")
        current = handle._impl.value
        try:
            cast = _cast(value, current)
        except (TypeError, ValueError) as error:
            raise Refused(f"{control.path!r} holds {current!r}, a {type(current).__name__}: {error}") from error
        if control.options is not None and cast not in control.options:
            raise Refused(f"{control.path!r} has the options {list(control.options)}, not {cast!r}")
        low, high, _step = control.range or (None, None, None)
        if not _within(cast, low, high):
            raise Refused(f"{control.path!r} takes {low} to {high}, not {cast!r}")
        self._apply(handle, cast)
        return control

    def _gated(self) -> None:
        if problem := self._gate():
            raise Refused(f"only in a full simulation: {problem}")

    def _apply(self, handle: Any, value: Any) -> None:
        """Change the handle and run its callbacks on viser's loop, as an update from a page is (`GuiApi`)."""
        gui, state = self._gui, handle._impl

        async def apply() -> None:
            if state.removed:
                raise Refused("the control was removed meanwhile")
            changed = state.value != value
            if not state.is_button and not changed:
                return
            state.value = value
            state.update_timestamp = time.time()
            if state.sync_cb is not None:
                state.sync_cb(REMOTE_CLIENT_ID, {"value": value})
            event = GuiEvent(RemoteClient(), REMOTE_CLIENT_ID, handle)  # type: ignore[arg-type]
            for callback in list(state.update_cb):
                if inspect.iscoroutinefunction(callback):
                    await callback(event)
                else:
                    gui._thread_executor.submit(callback, event).add_done_callback(print_threadpool_errors)

        asyncio.run_coroutine_threadsafe(apply(), gui._event_loop).result(APPLY_TIMEOUT)


class RemoteServer:
    """`RemoteGui` over HTTP on this PC only, on a thread of its own."""

    def __init__(self, remote: RemoteGui, port: int, log: Callable[[str], None]):
        """Listen on `port`, at once.

        Args:
            remote: The panel.
            port: The port, on 127.0.0.1.
            log: Told of every press and set done, in a line.

        Raises:
            OSError: The port is taken.
        """
        class Handler(BaseHTTPRequestHandler):
            def _answer(self, status: int, body: Any) -> None:
                data = json.dumps(body, default=repr).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self) -> None:  # noqa: N802 (http.server's name)
                url = urlparse(self.path)
                query = parse_qs(url.query)
                if url.path == "/controls":
                    self._answer(200, [control.as_dict() for control in remote.controls()])
                elif url.path == "/text":
                    self._answer(200, {"text": remote.text(query.get("path", [""])[0])})
                else:
                    self._answer(404, {"error": "GET /controls or /text?path=..."})

            def do_POST(self) -> None:  # noqa: N802
                try:
                    body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                    target = {"path": body.get("path"), "id": body.get("id")}
                    if self.path == "/press":
                        control = remote.press(value=body.get("value"), **target)
                    elif self.path == "/set":
                        control = remote.set(body["value"], **target)
                    else:
                        self._answer(404, {"error": "POST /press or /set"})
                        return
                    log(f"remote: {self.path[1:]} {control.path!r}"
                        + (f" = {body['value']!r}" if body.get("value") is not None else ""))
                    self._answer(200, {"ok": True, "path": control.path})
                except Refused as refusal:
                    self._answer(409, {"ok": False, "error": str(refusal)})
                except Exception as error:  # noqa: BLE001 (the caller gets every failure as an answer)
                    self._answer(400, {"ok": False, "error": f"{type(error).__name__}: {error}"})

            def log_message(self, *_args: Any) -> None:
                pass

        self._server = ThreadingHTTPServer((HOST, port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, name="remote gui", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop listening and free the port."""
        self._server.shutdown()
        self._server.server_close()
