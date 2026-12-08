#!/usr/bin/env python3
"""Workaround retest driver: walks the new run in schedule order. Actions of the target bars (J and R) run in God
mode; every other action is marked done without running, so the scene holds exactly the bars built before each target.
A God stop on a failure is left to the overseer (who skips and switches God on again); the driver just waits.
Log: retest_driver.log (one line per event)."""
import json, re, sys, time, urllib.request

PORT = 8098
TARGETS = set(sys.argv[1].split(","))
LOG = open("/home/jakob/ra/workspace/overnight_sim_1208/retest_driver.log", "a", buffering=1)
MONLOG_GLOB = "/home/jakob/husky_fake_lab_birrt/logs/"


def log(text):
    line = f"{time.strftime('%H:%M:%S')} {text}"
    LOG.write(line + "\n"); print(line, flush=True)


def call(path, body=None):
    request = urllib.request.Request(f"http://127.0.0.1:{PORT}{path}", data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=10) as answer:
            return json.loads(answer.read())
    except urllib.error.HTTPError as error:
        return json.loads(error.read() or b"{}")
    except Exception as error:  # the monitor may be restarting
        return {"ok": False, "error": repr(error)}


def press(path, value=None):
    return call("/press", {"path": path, "value": value})


def guide():
    text = call("/text?path=Assembly%20guide").get("text", "")
    lines = text.splitlines()
    head = lines[1] if len(lines) > 1 else ""
    match = re.match(r"(B\d+_[A-Z]+) · part (\d+) of (\d+)", head)
    stopped = next((line for line in lines if line.lower().startswith("guide god stopped")), "")
    return (match.group(1) if match else None), head, stopped, text


def mark_done(action):
    for attempt in range(12):
        press(f"Assembly / {action} done"); time.sleep(0.7)
        press(f"Assembly / {action} done?"); time.sleep(1.5)
        now, _head, _stopped, _text = guide()
        if now != action:
            return True
        time.sleep(2.0)
    return False


god = False
started = set()
last_stop = ""
idle_since = None
while True:
    action, head, stopped, text = guide()
    if action is None:
        if "every part is done" in text or "all done" in text.lower():
            log("FINISHED: the guide shows no action to do"); break
        if idle_since is None:
            idle_since = time.time()
        elif time.time() - idle_since > 120:
            log(f"NO ACTION shown for 2 min: {head!r}"); idle_since = time.time()
        time.sleep(2); continue
    idle_since = None
    bar, kind = action.split("_")
    if bar in TARGETS and kind in ("J", "R"):
        if stopped and action in started:
            if stopped != last_stop:
                log(f"STOPPED on {action}: {stopped[:200]}"); last_stop = stopped
            god = False  # the overseer switches God on again after its skip
            time.sleep(3); continue
        if not god:
            log(f"TARGET {action}: God on ({head})")
            press("Assembly guide / Mode", "God"); god = True; last_stop = ""; started.add(action)
            time.sleep(4)  # the stale "god stopped" line of the last stop clears with the new mode
        time.sleep(2); continue
    if god:
        press("Assembly guide / Mode", "Off"); time.sleep(0.5)
        press("Assembly guide / Cancel"); time.sleep(3); god = False
    ok = mark_done(action)
    log(f"marked {action} done without running" if ok else f"COULD NOT MARK {action}")
    if not ok:
        time.sleep(10)
