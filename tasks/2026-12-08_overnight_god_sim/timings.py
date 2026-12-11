#!/usr/bin/env python3
"""Per-step timing of the overnight sim run, from the monitor log.

Reads the monitor log (may still be growing), the process schedule, the offline carry results
and the overseer's REPORT.md; writes timings.json + timings.md beside this script and prints a
short summary. Stdlib only, read-only on everything but its own folder.

    python3 timings.py [monitor.log]
"""
import collections
import glob
import json
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = "/home/jakob/husky_fake_lab_birrt/logs/monitor_20261208_014844.log"
PROCESS = "/home/jakob/husky_fake_lab_birrt/drive/data_design_study/261207_sides_and_move_fix"
RUN_START = "guide: mode God from drive to the loading station for B20_J"

LINE = re.compile(r"^\[(\w+)\] \[(\d+\.\d+)\] (?:\[husky_monitor\]: )?(.*)$")
PLUGIN = re.compile(r"^\[([\w/ -]+)\] (.*)$")
ACTION = re.compile(r"(B\d+_(?:HR|H|J|R))(?=_|[^A-Za-z0-9_]|$)")
MOVE_LABEL = re.compile(r"^(B\d+_\w+): ([a-z][a-z ]*)$")
GUIDE_LABEL = re.compile(
    r"^(drive to the loading station for \S+|drive to \S+'s start(?: with the bar)?"
    r"|park \w+ \(\d+\): out of \S+'s way|mark \S+ done|B\d+_\w+: [a-z][a-z ]*?)(?:: (.*))?$")
SECONDARY = ("servo", "wiggle")  # parts of a movement that are not its main motion


def short(text, n=200):
    text = " ".join(str(text).split())
    return text if len(text) <= n else text[: n - 1] + "…"


def hms(t):
    return time.strftime("%H:%M:%S", time.localtime(t)) if t else None


def r1(x):
    return None if x is None else round(x, 1)


def kind_of(label):
    if label.startswith(("drive", "park")):
        return "drive"
    if label.startswith("mark "):
        return "mark"
    what = label.split(": ", 1)[1] if ": " in label else ""
    for key in ("wiggle", "by hand", "servo", "insert", "retreat", "gripper"):
        if key in what:
            return key
    return "move"


class Part:
    def __init__(self, label, action, t):
        self.label = label
        self.action = action
        self.kind = kind_of(label)
        m = MOVE_LABEL.match(label)
        self.movement = m.group(1) if m else None
        self.provisional = False
        self.first_t = t
        self.events = []        # (what, t, god_on, reason)
        self.replans = []       # guide "no plan ...; planning again" reasons
        self.redos = 0
        self.plan_tries = []    # {s, ok, planner, note}
        self.pending = []       # tamp tries since the last solved/failed line
        self.tamp_tries = []
        self.planner = None
        self.waypoints = None
        self.execs = []         # {start, end, result, reason}
        self.wall_s = 0.0
        self.notes = []
        self.insert = None
        self.length_m = None
        self.off_loading_deg = None  # "the arms are N° from the saved carry's loading posture"

    def note(self, text):
        text = short(text, 160)
        if text and text not in self.notes:
            self.notes.append(text)

    @property
    def failures(self):
        return [e for e in self.events if e[0] == "failed"]

    def outcome(self):
        closes = [e for e in self.events if e[0] in ("done", "skipped")]
        if not self.events:
            return "open"
        last = self.events[-1]
        failed = bool(self.failures)
        if last[0] == "failed":
            return "failed"
        if last[0] == "skipped":
            return "failed then skipped" if failed else "skipped"
        if failed:
            # a held transfer planned from somewhere else than the loading posture after a failure:
            # the overseer moved the arms (jumps are not in the log), the "done" is a short hop
            return "failed then done" + (" (arms moved by overseer)" if self.off_loading_deg else "")
        if self.replans:
            return "done after replan"
        if not last[2] and self.kind not in ("by hand", "mark"):
            return "done by overseer"
        return "done" if closes else "open"

    def category(self):
        o = self.outcome()
        if o == "done":
            return "done_by_itself"
        if o in ("done after replan", "failed then done"):
            return "done_after_retry"
        if o.startswith("failed then done"):
            return "done_after_arm_jump"
        if o.endswith("skipped"):
            return "skipped"
        if o == "done by overseer":
            return "done_by_overseer"
        return o  # failed / open

    def plan_s(self):
        vals = [p["s"] for p in self.plan_tries if p.get("s") is not None]
        return sum(vals) if vals else None

    def exec_s(self):
        vals = [e["end"] - e["start"] for e in self.execs if e.get("end")]
        return sum(vals) if vals else None

    def record(self):
        rec = {
            "label": self.label, "kind": self.kind, "outcome": self.outcome(),
            "failures": len(self.failures),
            "failure_reasons": [short(e[3]) for e in self.failures],
            "replans": len(self.replans),
            "replan_reasons": [short(r) for r in self.replans],
            "redos": self.redos,
            "plan_s": r1(self.plan_s()),
            "plan_tries": [{k: (r1(v) if k == "s" else v) for k, v in p.items()}
                           for p in self.plan_tries],
            "planner": self.planner, "waypoints": self.waypoints,
            "exec_s": r1(self.exec_s()),
            "execs": [{"start": hms(e["start"]), "s": r1(e["end"] - e["start"]) if e.get("end") else None,
                       "result": e.get("result"), "reason": short(e.get("reason", "")) or None}
                      for e in self.execs],
            "wall_s": r1(self.wall_s),
            "start": hms(self.first_t),
            "end": hms(self.events[-1][1]) if self.events else None,
        }
        if self.tamp_tries:
            rec["tamp_tries"] = self.tamp_tries
        if self.insert:
            rec["insert_result"] = self.insert
        if self.length_m is not None:
            rec["length_m"] = self.length_m
        if self.off_loading_deg is not None:
            rec["arms_off_loading_posture_deg"] = self.off_loading_deg
        if self.notes:
            rec["notes"] = self.notes
        return rec


class Run:
    def __init__(self):
        self.actions = collections.OrderedDict()   # id -> {first_t, end_t, parts: [Part]}
        self.started = False
        self.t0 = self.t_last = None
        self.god = False
        self.cursor = None       # time of the last part close / God on, while God is on
        self.stops = []
        self.stop = None
        self.soft_stops = []
        self.cur_drive = None
        self.cur_exec = None
        self.last_insert = None
        self.base_paths = {}
        self.stray_base_paths = 0
        self.presses = collections.Counter()
        self.tot = collections.Counter()  # plan_god, plan_stop, exec_god, exec_stop

    # ---- parts -------------------------------------------------------------------------
    def action(self, aid, t):
        if aid not in self.actions:
            self.actions[aid] = {"first_t": t, "end_t": None, "parts": [], "overseer": []}
        return self.actions[aid]

    def part(self, label, t):
        m = ACTION.search(label)
        if not m:
            return None
        act = self.action(m.group(1), t)
        for p in act["parts"]:
            if p.label == label:
                return p
        mm = MOVE_LABEL.match(label)
        if mm and not any(s in mm.group(2) for s in SECONDARY):
            for p in act["parts"]:
                if p.provisional and p.movement == mm.group(1):
                    p.label, p.kind, p.provisional = label, kind_of(label), False
                    return p
        p = Part(label, m.group(1), t)
        act["parts"].append(p)
        return p

    def main_part(self, movement, t):
        """The main motion part of a movement (planner lines only name the movement)."""
        m = ACTION.search(movement)
        if not m:
            return None
        act = self.action(m.group(1), t)
        for p in reversed(act["parts"]):
            if p.movement == movement and p.kind not in SECONDARY:
                return p
        p = Part(movement, m.group(1), t)
        p.movement, p.provisional, p.kind = movement, True, "move"
        act["parts"].append(p)
        return p

    def add_plan(self, part, s, ok, planner=None, note=None):
        if part is None:
            return
        part.plan_tries.append({"s": s, "ok": ok, "planner": planner, "note": short(note, 120) if note else None})
        if planner and (ok or not part.planner):
            part.planner = planner
        if s:
            self.tot["plan_god" if self.god else "plan_stop"] += s

    # ---- God / stops -------------------------------------------------------------------
    def god_on(self, t, label):
        self.god = True
        self.cursor = t
        if self.stop:
            self.stop["end"] = t
            self.stop["resumed_from"] = label
            self.stop = None

    def god_off(self, t, label, reason, action=None):
        self.god = False
        self.cursor = None
        if not self.stop:
            self.stop = {"start": t, "end": None, "part": label, "action": action,
                         "reason": short(reason), "resumed_from": None,
                         "presses": collections.Counter(), "operator": []}
            self.stops.append(self.stop)

    def close(self, part, what, t, reason=None):
        if self.god and self.cursor is not None:
            part.wall_s += t - self.cursor
            self.cursor = t
        part.events.append((what, t, self.god, reason))

    # ---- lines -------------------------------------------------------------------------
    def feed(self, raw):
        m = LINE.match(raw)
        if not m:
            return
        t, text = float(m.group(2)), m.group(3)
        if not self.started:
            if RUN_START not in text:
                return
            self.started, self.t0 = True, t
        self.t_last = t
        pm = PLUGIN.match(text)
        plugin, body = (pm.group(1), pm.group(2)) if pm else ("", text)
        if plugin == "ticks":
            return
        if plugin in ("assembly_guide", "movement_exec", "motion_planner", "assembly_run"):
            for aid in set(ACTION.findall(body)):
                self.action(aid, t)
        handler = {
            "assembly_guide": self.guide, "movement_exec": self.movement_exec,
            "motion_planner": self.motion_planner, "base_planner": self.base,
            "base_planner_panel": self.base, "assembly_run": self.assembly_run,
        }.get(plugin)
        if handler:
            handler(t, body)
        elif body.startswith("remote: "):
            mm = re.match(r"remote: (?:press|set) '([^']*)'(?: = (.*))?", body)
            if mm:
                key = mm.group(1) + (" = " + mm.group(2) if mm.group(2) else "")
                self.presses[key] += 1
                if self.stop:
                    self.stop["presses"][key] += 1
        elif "SOFT STOP" in body:
            mm = re.match(r"robot (\S+): SOFT STOP: (.*)", body)
            cur = self.cur_exec
            self.soft_stops.append({
                "time": hms(t), "robot": mm.group(1) if mm else None,
                "reason": short(mm.group(2) if mm else body),
                "during": cur.label if cur else None, "action": cur.action if cur else None,
                "s_into_exec": r1(t - cur.execs[-1]["start"]) if cur and cur.execs else None})
            if cur:
                cur.note("SOFT STOP: " + (mm.group(2) if mm else body))

    def guide(self, t, body):
        m = re.match(r"guide(?: \(God\))?: (.*)$", body)
        if not m:
            mm = re.match(r"plan (\S+) \(arm planner\): (\w+): ([\d.]+) s.*?(?:found in ([\d.]+) s)?$", body)
            if mm:
                p = self.main_part(mm.group(1), t)
                self.add_plan(p, float(mm.group(4)) if mm.group(4) else None, True, "arm planner " + mm.group(2))
                return
            mm = re.match(r"plan (\S+): (.*)", body)
            if mm and ACTION.search(mm.group(1)):
                p = self.main_part(mm.group(1), t)
                off = re.match(r"the arms are ([\d.]+)° .*loading posture", mm.group(2))
                if off:
                    p.off_loading_deg = float(off.group(1))
                p.note("plan: " + mm.group(2))
                return
            mm = re.match(r"operator: (.*)", body)
            if mm and mm.group(1) not in ("done",) and not mm.group(1).startswith("choose Mode: 'God'"):
                if self.stop:
                    self.stop["operator"].append(short(mm.group(1), 80))
                mode = re.match(r"choose Mode: '(.*)'", mm.group(1))
                if mode and self.god:
                    self.god_off(t, None, "operator chose mode " + mode.group(1))
            return
        g = m.group(1)
        mm = re.match(r"mode God from (.*)$", g)
        if mm:
            self.god_on(t, mm.group(1))
            return
        mm = re.match(r"God ends: (.+?) failed: (.*)$", g)
        if mm:
            p = self.part(mm.group(1), t)
            reason = re.sub(r"^failed: ", "", mm.group(2))
            if p:
                self.arm_fail_seconds(p, reason)
                self.close(p, "failed", t, reason)
            self.god_off(t, mm.group(1), reason, p.action if p else None)
            return
        mm = re.match(r"no plan for (.+?) \((?!\d{4}\))(.*)\); planning again, try (\d+) of (\d+)$", g)
        if mm:
            p = self.part(mm.group(1), t)
            if p:
                p.replans.append(mm.group(2))
                self.arm_fail_seconds(p, mm.group(2))
            return
        mm = re.match(r"redo from (.+?)(?:; .*)?$", g)
        if mm:
            p = self.part(mm.group(1), t)
            if p:
                p.redos += 1
                self.actions[p.action]["overseer"].append(hms(t) + " redo from " + mm.group(1))
            return
        mm = re.match(r"planning (B\d+)'s carry again \(class (\w+)\)", g)
        if mm:
            aid = mm.group(1) + "_J"
            self.action(aid, t)["overseer"].append("%s carry planned again (class %s)" % (hms(t), mm.group(2)))
            return
        mm = re.match(r"(.+) (done|skipped)$", g)
        if mm and GUIDE_LABEL.match(mm.group(1)) and not mm.group(1).endswith(")"):
            p = self.part(mm.group(1), t)
            if p:
                self.close(p, mm.group(2), t)
                if p is self.cur_drive:
                    self.cur_drive = None
            return
        mm = GUIDE_LABEL.match(g)
        if mm:
            p = self.part(mm.group(1), t)
            if not p:
                return
            detail = mm.group(2) or ""
            if p.kind == "drive":
                self.cur_drive = p
                if "nothing to drive" in detail:
                    p.note("already at the goal")
            elif p.kind == "wiggle" and detail.startswith("turning centre"):
                p.note(detail)
            elif detail.startswith("Done anyway"):
                p.note(detail)

    def arm_fail_seconds(self, part, reason):
        """Planning seconds of a failed arm-planner try; tamp and base tries have their own lines."""
        if part.kind == "drive" or "tamp." in reason:
            return
        mm = re.search(r"no path found in ([\d.]+) s|timed out after ([\d.]+) ?s", reason)
        if mm:
            self.add_plan(part, float(mm.group(1) or mm.group(2)), False, "arm planner", reason)
        elif "(arm planner)" in reason or reason.startswith("no plan"):
            self.add_plan(part, None, False, "arm planner", reason)

    def motion_planner(self, t, body):
        mm = re.match(r"(\S+): tamp\.(\w+) try (\d+)/(\d+): (.*)$", body)
        if mm:
            rest = mm.group(5)
            ok = re.match(r"path of (\d+) waypoints in ([\d.]+) s(?:; (.*))?", rest)
            no = re.match(r"no path in ([\d.]+) s(?: \(tamp: ([\w-]+)\))?", rest)
            if not ok and not no:
                return
            p = self.main_part(mm.group(1), t)
            tr = {"try": int(mm.group(3)), "of": int(mm.group(4)), "time": hms(t)}
            if ok:
                tr.update(result="path", s=float(ok.group(2)), waypoints=int(ok.group(1)),
                          label=short(ok.group(3) or "", 90) or None)
            else:
                tr.update(result="no path", s=float(no.group(1)), label=no.group(2))
            p.tamp_tries.append(tr)
            p.pending.append(tr["s"])
            return
        mm = re.match(r"plan (\S+): (\w+) solved by (\S+): (\d+) waypoints, (\d+) tries, ([\d.]+) s", body)
        if mm:
            p = self.main_part(mm.group(1), t)
            p.waypoints = int(mm.group(4))
            p.pending = []
            self.add_plan(p, float(mm.group(6)), True, mm.group(3), "%s, %s tries" % (mm.group(2), mm.group(5)))
            return
        mm = re.match(r"plan (\S+): (\w+) failed: (.*)$", body)
        if mm:
            p = self.main_part(mm.group(1), t)
            planner = re.match(r"([\w.]+): ", mm.group(3))
            s = sum(p.pending) if p.pending else None
            p.pending = []
            self.add_plan(p, s, False, planner.group(1) if planner else None, mm.group(3))

    def base(self, t, body):
        d = self.cur_drive
        mm = re.match(r"Lattice \(hybrid A\*\): ([\d.]+) m, ([\d.]+) s, found in ([\d.]+) s", body)
        if mm:
            if d and not (d.plan_tries and d.plan_tries[-1].get("_t") == int(t)):
                self.add_plan(d, float(mm.group(3)), True, "Lattice (hybrid A*)")
                d.plan_tries[-1]["_t"] = int(t)
            return
        mm = re.match(r"no path for (\w+): (.*)$", body)
        if mm:
            if d:
                s = re.search(r"no path found in ([\d.]+) s", mm.group(2))
                self.add_plan(d, float(s.group(1)) if s else None, False, "Lattice (hybrid A*)", mm.group(2))
            return
        mm = re.match(r"base path (\d+) sent to (\S+): ([\d.]+) m, (\d+) waypoints", body)
        if mm:
            if d:
                d.execs.append({"start": t, "end": None, "result": None, "god": self.god})
                d.length_m, d.waypoints = float(mm.group(3)), int(mm.group(4))
                self.base_paths[mm.group(1)] = d
            else:
                self.stray_base_paths += 1
            return
        mm = re.match(r"base path (\d+) on (\S+): (\w+)(.*)$", body)
        if mm and mm.group(1) in self.base_paths:
            d = self.base_paths.pop(mm.group(1))
            for e in reversed(d.execs):
                if e["end"] is None:
                    e["end"], e["result"] = t, mm.group(3)
                    if mm.group(3) != "done":
                        e["reason"] = (mm.group(3) + mm.group(4)).strip()
                    self.tot["exec_god" if self.god else "exec_stop"] += t - e["start"]
                    break

    def movement_exec(self, t, body):
        mm = re.match(r"Exec (\S+): (.+?): (done|failed|refused|cancelled|canceled) — (.*)$", body)
        if mm:
            p = self.part("%s: %s" % (mm.group(1), mm.group(2)), t)
            if p:
                for e in reversed(p.execs):
                    if e["end"] is None:
                        e["end"], e["result"] = t, mm.group(3)
                        if mm.group(3) != "done":
                            e["reason"] = mm.group(4)
                        self.tot["exec_god" if self.god else "exec_stop"] += t - e["start"]
                        break
                if p is self.cur_exec:
                    self.cur_exec = None
            return
        mm = re.match(r"Exec (\S+): (.+) on (\w+) \(\d+\): ", body)
        if mm:
            p = self.part("%s: %s" % (mm.group(1), mm.group(2)), t)
            if p:
                p.execs.append({"start": t, "end": None, "result": None})
                self.cur_exec = p
                if p.kind == "insert":
                    self.last_insert = p
            return
        mm = re.search(r"insert: ([A-Z][A-Z_]{3,}): (.*)$", body)
        if mm and self.last_insert:
            self.last_insert.insert = short(mm.group(1) + ": " + mm.group(2), 160)
            return
        if "did NOT reach" in body and self.cur_exec:
            self.cur_exec.note(body)

    def assembly_run(self, t, body):
        mm = re.match(r"(\S+) (marked done|reopened) in run", body)
        if mm and ACTION.fullmatch(mm.group(1)):
            a = self.action(mm.group(1), t)
            a["end_t"] = t if mm.group(2) == "marked done" else None
            if mm.group(2) == "reopened":
                a["overseer"].append(hms(t) + " reopened")


# ---- side inputs ---------------------------------------------------------------------------
def load_schedule():
    try:
        with open(os.path.join(PROCESS, "process.json")) as f:
            schedule = list(json.load(f)["schedule"])
    except Exception:
        return [], {}
    info = {}
    for aid in schedule:
        try:
            with open(os.path.join(PROCESS, "actions", aid + ".json")) as f:
                a = json.load(f)
            info[aid] = {"robot": str(a.get("robot", "")).split("/")[-1] or None,
                         "bar": str(a.get("bar", "")).split("/")[-1] or None,
                         "movements": [m.get("id") for m in a.get("movements", [])]}
        except Exception:
            info[aid] = {}
    return schedule, info


def load_carry():
    carry = {}
    try:
        with open(os.path.join(HERE, "carry_batch_summary.txt")) as f:
            for line in f:
                m = re.match(r"(\S+) rc=(\S+) (carry|none) (\d+)s", line.strip())
                if m:
                    carry[m.group(1)] = {"result": m.group(3), "rc": m.group(2), "batch_s": int(m.group(4))}
    except OSError:
        pass
    for path in glob.glob(os.path.join(HERE, "carry_logs", "*.log")):
        bar = os.path.basename(path)[:-4]
        c = carry.setdefault(bar, {})
        try:
            with open(path, errors="replace") as f:
                for line in f:
                    m = re.search(r"M1 FAILED: (\w+)", line)
                    if m:
                        c["m1_failed"] = m.group(1)
                    m = re.search(r"\[timing\] M1: ([\d.]+) s", line)
                    if m:
                        c["m1_s"] = float(m.group(1))
                    m = re.search(r"'start': \{'carry': '(\w+)'", line)
                    if m:
                        c["class"] = m.group(1)
        except OSError:
            pass
    return carry


def load_report(t0):
    """REPORT.md entries ('- HH:MM ...') as (unix time, text); times are on the run's night."""
    entries = []
    try:
        with open(os.path.join(HERE, "REPORT.md"), errors="replace") as f:
            lines = f.read().splitlines()
    except OSError:
        return entries
    base = time.localtime(t0)
    midnight = time.mktime((base.tm_year, base.tm_mon, base.tm_mday, 0, 0, 0, 0, 0, -1))
    cur = None
    for line in lines:
        m = re.match(r"- (\d{2}):(\d{2})", line)
        if m:
            t = midnight + int(m.group(1)) * 3600 + int(m.group(2)) * 60
            if t < t0 - 3600:
                t += 86400
            cur = [t, line[2:].strip()]
            entries.append(cur)
        elif cur and line.strip() and not line.startswith("#"):
            cur[1] += " " + line.strip()
        elif line.startswith("#"):
            cur = None
    return entries


# ---- outputs -------------------------------------------------------------------------------
def build(run, schedule, info, carry, report):
    order = [a for a in schedule] + [a for a in run.actions if a not in schedule]
    now = run.t_last
    stops = []
    for s in run.stops:
        end = s["end"] or now
        notes = [short(txt, 300) for (rt, txt) in report if s["start"] - 120 <= rt <= end + 30]
        stops.append({"start": hms(s["start"]), "end": hms(s["end"]), "s": r1(end - s["start"]),
                      "open": s["end"] is None, "action": s["action"], "part": s["part"],
                      "reason": s["reason"], "resumed_from": s["resumed_from"],
                      "presses": dict(s["presses"]), "operator": s["operator"][:12],
                      "report_notes": notes, "_a": s["start"], "_b": end})
    actions = []
    counts = collections.defaultdict(collections.Counter)
    bars = []
    for aid in order:
        inf = info.get(aid, {})
        m = re.match(r"(B\d+)_(\w+)$", aid)
        rec = {"id": aid, "bar": inf.get("bar") or (m.group(1) if m else None),
               "robot": inf.get("robot"), "kind": m.group(2) if m else None}
        a = run.actions.get(aid)
        if not a:
            rec.update(status="not reached", start=None, end=None, seconds=None, parts=[])
            actions.append(rec)
            continue
        end = a["end_t"]
        rec.update(status="done" if end else "in progress", start=hms(a["first_t"]), end=hms(end),
                   seconds=r1(end - a["first_t"]) if end else None)
        parts = [p.record() for p in a["parts"]]
        b = end or now
        rec["stopped_s"] = r1(sum(max(0.0, min(b, s["_b"]) - max(a["first_t"], s["_a"])) for s in stops))
        rec["plan_s"] = r1(sum(p["plan_s"] or 0 for p in parts))
        rec["exec_s"] = r1(sum(p["exec_s"] or 0 for p in parts))
        if a["overseer"]:
            rec["overseer"] = a["overseer"]
        notes = [{"time": hms(rt), "text": short(txt, 300)} for (rt, txt) in report
                 if re.search(r"\b%s(?![A-Za-z0-9])" % re.escape(aid), txt)]
        if notes:
            rec["report_notes"] = notes
        if rec["kind"] == "J" and rec["bar"] in carry:
            rec["carry_offline"] = carry[rec["bar"]]
        rec["parts"] = parts
        for p in a["parts"]:
            counts[p.kind][p.category()] += 1
        if rec["kind"] == "J":
            bad = collections.defaultdict(list)
            for p in parts:
                if p["outcome"] != "done":
                    name = p["label"]
                    if name.startswith("B"):
                        name = name.split(": ", 1)[-1]
                        if p["kind"] == "servo":
                            name = p["label"].split(": ")[0].split("_")[-1] + " servo"
                    elif name.startswith("drive to the loading"):
                        name = "drive to station"
                    elif name.startswith("drive"):
                        name = "drive in"
                    elif name.startswith("park"):
                        name = name.split(":")[0]
                    bad[p["outcome"]].append(name)
            status = "clean" if not bad else "; ".join("%s: %s" % (k, ", ".join(v)) for k, v in bad.items())
            if not end:
                status = "in progress" + ("" if not bad else " — " + status)
            rec["bar_status"] = status
            bars.append({"bar": rec["bar"], "action": aid, "status": status, "seconds": rec["seconds"]})
        actions.append(rec)
    wall = (now - run.t0) if run.t0 else 0
    stopped = sum(s["s"] for s in stops)
    for s in stops:
        del s["_a"], s["_b"]
    plan_by_kind = collections.Counter()
    exec_by_kind = collections.Counter()
    for a in run.actions.values():
        for p in a["parts"]:
            plan_by_kind[p.kind] += p.plan_s() or 0
            exec_by_kind[p.kind] += p.exec_s() or 0
    done_actions = [a for a in actions if a["status"] == "done"]
    js = [a for a in actions if a["kind"] == "J" and a["status"] == "done"]
    summary = {
        "log": run.log, "log_until": hms(now), "run_start": hms(run.t0),
        "run_wall_s": r1(wall), "actions_done": len(done_actions), "actions_total": len(order),
        "god_on_s": r1(wall - stopped), "stopped_waiting_s": r1(stopped), "stops": len(stops),
        "planning_s": {"god_on": r1(run.tot["plan_god"]), "during_stops": r1(run.tot["plan_stop"])},
        "executing_s": {"god_on": r1(run.tot["exec_god"]), "during_stops": r1(run.tot["exec_stop"])},
        "other_god_on_s": r1(wall - stopped - run.tot["plan_god"] - run.tot["exec_god"]),
        "planning_s_by_kind": {k: r1(v) for k, v in plan_by_kind.items() if v},
        "executing_s_by_kind": {k: r1(v) for k, v in exec_by_kind.items() if v},
        "parts_by_kind": {k: dict(v) for k, v in sorted(counts.items())},
        "j_actions_done": len(js), "j_actions_clean": sum(1 for a in js if a["bar_status"] == "clean"),
        "soft_stops": run.soft_stops,
        "remote_presses": dict(run.presses.most_common()),
        "base_paths_outside_guide_drives": run.stray_base_paths,
        "bars": bars, "stops_list": stops,
    }
    return {"summary": summary, "actions": actions}


def fmt_s(s):
    if s is None:
        return ""
    return "%.0f" % s if s >= 10 else "%.1f" % s


def dur(s):
    s = int(round(s or 0))
    return "%d:%02d:%02d" % (s // 3600, s % 3600 // 60, s % 60)


def part_note(p):
    bits = []
    if p["planner"]:
        bits.append(p["planner"].replace("tamp.plan_constrained_dual_arm", "tamp dual arm"))
    if p["waypoints"]:
        bits.append("%d wp" % p["waypoints"])
    tries = p.get("tamp_tries") or []
    if tries:
        bits.append("tries: " + ", ".join(
            "%s %s s%s" % ("ok" if t["result"] == "path" else "no", fmt_s(t["s"]),
                           " (%s)" % t["label"] if t["result"] != "path" and t.get("label") else "")
            for t in tries))
    elif len(p["plan_tries"]) > 1:
        bits.append("plan tries: " + ", ".join(
            ("ok " if t["ok"] else "no ") + (fmt_s(t["s"]) or "?") for t in p["plan_tries"]))
    if p.get("insert_result"):
        bits.append(short(p["insert_result"], 70))
    if p["redos"]:
        bits.append("redo ×%d" % p["redos"])
    for r in p["failure_reasons"][:2]:
        bits.append("FAIL: " + short(r, 110))
    if len(p["failure_reasons"]) > 2:
        bits.append("+%d more failures" % (len(p["failure_reasons"]) - 2))
    if not p["failure_reasons"] and p["replan_reasons"]:
        bits.append("replan: " + short(p["replan_reasons"][0], 90))
    for n in p.get("notes", []):
        if not n.startswith("SOFT STOP") or not p["failure_reasons"]:
            bits.append(short(n, 90))
    return "; ".join(bits).replace("|", "/")


def summary_lines(data):
    s = data["summary"]
    lines = [
        "run %s -> %s (log end): wall %s; %d of %d actions done; %d of %d finished J actions clean" % (
            s["run_start"], s["log_until"], dur(s["run_wall_s"]), s["actions_done"], s["actions_total"],
            s["j_actions_clean"], s["j_actions_done"]),
        "God on %s | stopped waiting for the overseer %s in %d stops" % (
            dur(s["god_on_s"]), dur(s["stopped_waiting_s"]), s["stops"]),
        "while God on: planning %s, executing %s, other (wiggle, confirms, servo, waits) %s" % (
            dur(s["planning_s"]["god_on"]), dur(s["executing_s"]["god_on"]), dur(s["other_god_on_s"])),
        "during stops: planning %s, executing %s" % (
            dur(s["planning_s"]["during_stops"]), dur(s["executing_s"]["during_stops"])),
        "planning s by kind: " + ", ".join("%s %s" % (k, fmt_s(v)) for k, v in s["planning_s_by_kind"].items()),
        "executing s by kind: " + ", ".join("%s %s" % (k, fmt_s(v)) for k, v in s["executing_s_by_kind"].items()),
    ]
    for k, c in s["parts_by_kind"].items():
        lines.append("%-8s by itself %3d | after retry %2d | after arm jump %d | skipped %2d | by overseer %2d | failed %d | open %d" % (
            k, c.get("done_by_itself", 0), c.get("done_after_retry", 0), c.get("done_after_arm_jump", 0), c.get("skipped", 0),
            c.get("done_by_overseer", 0), c.get("failed", 0), c.get("open", 0)))
    lines.append("soft stops: " + ("; ".join("%s %s" % (x["time"], x["during"] or "?") for x in s["soft_stops"]) or "none"))
    return lines


def write_md(data, path):
    s = data["summary"]
    out = ["# Step timings — overnight sim run", "",
           "From `%s`, by `timings.py`. Times are local; seconds are from the log's own figures "
           "(plan) and Exec start→end (exec)." % s["log"], "", "## Summary", ""]
    out += ["- " + l for l in summary_lines(data)[:6]]
    out += ["", "| part kind | by itself | after retry | after arm jump | skipped | by overseer | failed | open |",
            "|---|---|---|---|---|---|---|---|"]
    for k, c in s["parts_by_kind"].items():
        out.append("| %s | %d | %d | %d | %d | %d | %d | %d |" % (
            k, c.get("done_by_itself", 0), c.get("done_after_retry", 0), c.get("done_after_arm_jump", 0), c.get("skipped", 0),
            c.get("done_by_overseer", 0), c.get("failed", 0), c.get("open", 0)))
    out += ["", "### Soft stops", ""]
    out += ["- %s %s, %s s into the move: %s" % (x["time"], x["during"], fmt_s(x["s_into_exec"]), x["reason"])
            for x in s["soft_stops"]] or ["- none"]
    out += ["", "### Bars (J action)", "", "| bar | s | status |", "|---|---|---|"]
    out += ["| %s | %s | %s |" % (b["bar"], fmt_s(b["seconds"]), b["status"]) for b in s["bars"]]
    out += ["", "### Stops (God ended → God on again)", "", "| at | s | part | reason | resumed from |", "|---|---|---|---|---|"]
    for x in s["stops_list"]:
        out.append("| %s | %s%s | %s | %s | %s |" % (
            x["start"], fmt_s(x["s"]), " (open)" if x["open"] else "", x["part"] or "",
            short(x["reason"], 110).replace("|", "/"), x["resumed_from"] or ""))
    out += ["", "## Actions", ""]
    for a in data["actions"]:
        if a["status"] == "not reached":
            continue
        head = "### %s — %s, %s, %s–%s" % (a["id"], a["bar"], a["robot"], a["start"], a["end"] or "…")
        if a["seconds"] is not None:
            head += " (%s s; plan %s, exec %s, stopped %s)" % (
                fmt_s(a["seconds"]), fmt_s(a["plan_s"]), fmt_s(a["exec_s"]), fmt_s(a["stopped_s"]))
        out += [head, ""]
        c = a.get("carry_offline")
        if c:
            out += ["Offline carry: %s%s%s%s" % (
                c.get("result", "?"), ", class %s" % c["class"] if c.get("class") else "",
                ", M1 %s s" % fmt_s(c["m1_s"]) if c.get("m1_s") is not None else "",
                ", M1 failed: %s" % c["m1_failed"] if c.get("m1_failed") else ""), ""]
        if a.get("overseer"):
            out += ["Overseer: " + "; ".join(a["overseer"]), ""]
        out += ["| part | outcome | plan s | exec s | wall s | note |", "|---|---|---|---|---|---|"]
        for p in a["parts"]:
            label = p["label"]
            if label.startswith(a["id"] + "_"):
                label = label[len(a["id"]) + 1:]
            out.append("| %s | %s | %s | %s | %s | %s |" % (
                label, p["outcome"], fmt_s(p["plan_s"]), fmt_s(p["exec_s"]), fmt_s(p["wall_s"]) if p["wall_s"] else "",
                part_note(p)))
        out.append("")
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def main():
    log = sys.argv[1] if len(sys.argv) > 1 else LOG
    run = Run()
    run.log = log
    try:
        with open(log, errors="replace") as f:
            for raw in f:
                if raw.startswith("["):
                    run.feed(raw.rstrip("\n"))
    except OSError as exc:
        print("cannot read %s: %s" % (log, exc))
    if not run.started:
        print("the run's start line was not found in %s" % log)
        return 1
    schedule, info = load_schedule()
    data = build(run, schedule, info, load_carry(), load_report(run.t0))
    for a in data["actions"]:
        for p in a["parts"]:
            for t in p["plan_tries"]:
                t.pop("_t", None)
    with open(os.path.join(HERE, "timings.json"), "w") as f:
        json.dump(data, f, indent=1, ensure_ascii=False)
    write_md(data, os.path.join(HERE, "timings.md"))
    lines = summary_lines(data)
    print("\n".join(lines[:15]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
