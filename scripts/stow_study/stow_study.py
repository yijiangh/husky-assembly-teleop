"""Proposed stow postures after each bar's retreat, from the 8 Dec night run (offline; read-only on the Drive).

For every bar: the scene at its `<bar>_R_home` step (build placed, built bars, the other robots as recorded), Cindy's
arms at the end of the recorded retreat. Each arm is folded within the configuration it has (elbow and wrist_2 keep
their side, wrist_3 stays), a family of candidates per arm; kept are those free with the arm planner's margins, ranked
by how far they reach from the base; the pair is taken that a straight joint move reaches without a hit, else the most
compact free pair with one arm search. Writes stow_study.pkl for stow_view.py and prints a table.

Usage: python3 stow_study.py [BAR ...]
"""
import dataclasses, itertools, json, math, os, pickle, sys, threading, time
from pathlib import Path
import numpy as np
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.ids import robot_id, link_id
from scaffolding_assembly_core.kinematics import link_poses
from scaffolding_assembly_core.mirrors.compas_fab import CompasFabMirror
from scaffolding_assembly_core.robot import RobotObject
from scaffolding_assembly_core.scene import Scene
from husky_assembly_teleop.config import robot_config_from_serial
from husky_assembly_teleop.plugins.arm_planner import planner
from husky_assembly_teleop.plugins.process.loading import load_process
from husky_assembly_teleop.plugins.process.placement import placed
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names, turn_limits
from husky_assembly_teleop.shared.assembly_planning.process_steps import loaded_process
from husky_assembly_teleop.shared.assembly_planning.tamp_route import _route, classify
from husky_assembly_teleop.shared.assembly_planning.route_search import FreeSearch
from husky_assembly_teleop.shared.planner.plan_margins import ARM_PLAN_MARGINS, mirror_parts, tool_arms
from husky_assembly_teleop.world.kinematics import stow_joints
from husky_assembly_teleop.world.lab import floor_body, platform_links

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DATA = Path(os.environ.get("STOW_DATA", REPO / "data"))
# The process folder (a mock Drive copy is enough) and the run whose recorded retreats are the start postures.
PROC = Path(os.environ.get("STOW_PROCESS", Path.home() / "husky_fake_lab_birrt/drive/data_design_study/261207_sides_and_move_fix"))
RUN = PROC / "runs" / os.environ.get("STOW_RUN", "20261208_014937")
OUT = Path(os.environ.get("STOW_OUT", REPO / "temp/stow_study"))   # results (pickles); temp/ is not in git
OUT.mkdir(parents=True, exist_ok=True)
PLACEMENT = Pose((-0.75, 0.0, -0.015))
STEP = 0.005          # rad between checks along a straight joint move, as the arm planner's fine check
OWN_ARM = 0.0005      # m a tool keeps from the links of its own arm
KEEP = 10             # most compact free candidates kept per arm
D = math.radians
ARMS = ("left_ur_arm", "right_ur_arm")
REACH_LINKS = ("forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link", "tool0")
TOOL_TIP = 0.22       # m along tool0's z: the scaffolding tool's far end, roughly


def pose(v): return Pose.from_arrays(v[:3], v[3:])


def load():
    loaded = loaded_process(placed(load_process(PROC, DATA), PLACEMENT))
    robots = tuple(robot_config_from_serial(s.serial, DATA) for s in loaded.process.robots.values() if s.serial)
    return loaded, robots


def scene_at_home(loaded, robots, bar):
    """The route of `<bar>_R_home` in the run's scene, Cindy's arms at the recorded retreat's end."""
    rec = json.load(open(RUN / f"movements/{bar}_R/{bar}_R_retreat.1.json"))
    b = rec["basis"]; end = dict(zip(rec["plan"]["joint_names"], rec["plan"]["rows"][-1]))
    step = next(s for s in loaded.steps if s.movement.id == f"{bar}_R_home")
    snap = {}
    for cfg in robots:
        live = robot_id(cfg.serial); j = stow_joints(cfg, cfg.model.movable_joints)
        if cfg.serial == b["serial"]:
            j.update(b["start"]); j.update(end); base = pose(b["base"])
        else:
            j.update(b["others"][live]["joints"]); base = pose(b["others"][live]["base"])
        snap[live] = RobotObject(live, cfg.model, base, j)
    touches = tuple(link_id(robot_id(c.serial), l) for c in robots for l in platform_links(c.model))
    floor = floor_body("obstacles", None, touches)
    snapshot = Scene(robots=snap, bodies={floor.id: floor})
    mirror = CompasFabMirror(robot_id(b["serial"]))
    spec = classify(loaded.process, step.action, step.movement, False)
    route = _route(mirror, loaded, step, snapshot, robots, spec, ignore_built=b["ignore_built"],
                   obstacles_collide=b["obstacles_collide"], goal_joints=None, abort=threading.Event(),
                   log=lambda t: None, search=FreeSearch(roadmap_root=""))
    route.prepare()
    return route, b["serial"], rec["outcome"].get("reason", "")


def reach(urdf, base, joints, arm):
    """How far the arm reaches from the base's centre, horizontally, m; and its highest point, m."""
    links = [f"{arm}_{l}" for l in REACH_LINKS]
    poses = link_poses(urdf, base, joints, links)
    pts = [np.array(poses[l].position) for l in links]
    tool = poses[f"{arm}_tool0"]
    from scipy.spatial.transform import Rotation
    pts.append(np.array(tool.position) + Rotation.from_quat(tool.orientation).apply([0, 0, TOOL_TIP]))
    centre = np.array(base.position)
    return max(float(np.hypot(*(p - centre)[:2])) for p in pts), max(float(p[2]) for p in pts)


def candidates(q, lower, upper):
    """One arm folded within its configuration: (pan, lift, elbow, wrist_1, wrist_2, wrist_3) tuples.

    The elbow folds on the side it is on, wrist_2 opens on its side, wrist_3 stays; the shoulder lift and wrist_1
    are swept over their range, the pan a little either way.
    """
    pan, lift, elbow, w1, w2, w3 = q
    se = 1.0 if elbow >= 0 else -1.0
    s2 = 1.0 if w2 >= 0 else -1.0
    out = []
    for e in (se * D(150), se * D(130), se * D(110)):
        for l in np.arange(lower[1] + D(5), upper[1], D(20)):
            for w1n in np.arange(-math.pi, math.pi, D(30)):
                for w2n in (s2 * D(90), s2 * D(60)):
                    for dp in (0, -30, 30):
                        c = (pan + D(dp), float(l), e, float(w1n), w2n, w3)
                        if all(lo <= v <= hi for v, lo, hi in zip(c, lower, upper)):
                            out.append(c)
    return out


def straight_hit(check, a, b):
    """The first pair a straight joint move from a to b comes too close to, with how far along; None if clear."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    count = max(1, int(np.ceil(np.max(np.abs(b - a)) / STEP)))
    for k in range(1, count + 1):
        pair = check(tuple(a + (b - a) * k / count))
        if pair is not None:
            return tuple(sorted(pair)), k / count
    return None


def study(loaded, robots, bar):
    began = time.time()
    route, serial, retreat_note = scene_at_home(loaded, robots, bar)
    mirror, names, scene = route.mirror, list(route.names), route.scene
    rid = robot_id(serial); robot = scene.robots[rid]; urdf = robot.model.urdf; base = robot.base
    mirror.sync(scene)
    start = tuple(float(robot.joints[n]) for n in names)
    home = tuple(float(v) for v in route.goal) if getattr(route, "goal", None) is not None else None
    if home is None:
        act = json.load(open(PROC / f"actions/{bar}_R.json"))
        hj = [m for m in act["movements"] if m["id"] == f"{bar}_R_home"][0]["target"]["robots"]["robots/cindy"]["joints"]
        home = tuple(float(hj[n]) for n in names)
    lower, upper = turn_limits(urdf, names)
    # ! Clamped at the start only: pairs already closer there keep what they have; a stow must keep the full margins.
    # ! A tool against the links of its own arm keeps OWN_ARM only (the tool sits about 1 cm from wrist_1 in most
    #   postures; the held-transfer work uses the same rule). Everything else keeps the full margins.
    clamped = ARM_PLAN_MARGINS.clamped_at(mirror, names, start, start)
    pairs = clamped.pair_margins(mirror)
    parts = mirror_parts(mirror)
    for tool, prefix in tool_arms(mirror).items():
        for part in parts:
            if part.startswith(prefix):
                key = frozenset((tool, part)); pairs[key] = min(pairs.get(key, OWN_ARM), OWN_ARM)
    check = mirror.search_check(names, clamped.default, pair_margins=pairs)
    start_hit = check(start)
    idx = {arm: [names.index(n) for n in arm_joint_names(arm)] for arm in ARMS}
    per_arm = {}
    for arm in ARMS:
        i = idx[arm]; q = [start[k] for k in i]
        found = []
        for c in candidates(q, [lower[k] for k in i], [upper[k] for k in i]):
            full = list(start)
            for k, v in zip(i, c): full[k] = v
            if check(tuple(full)) is None:
                r, h = reach(urdf, base, {**robot.joints, **dict(zip(names, full))}, arm)
                found.append((r, h, c))
        found.sort(key=lambda t: t[0])
        # The most compact ones this arm reaches by a straight joint move (the other arm still); one per (elbow, lift).
        # Where few of those are reached, the ones nearest the arm as it stands are tried too.
        seen, kept, tested = set(), [], 0
        near = sorted(found, key=lambda t: max(abs(x - y) for x, y in zip(t[2], q)))
        for order, most in ((found, 150), (near, 150)):
            tries = 0
            for r, h, c in order:
                key = (round(c[2], 2), round(c[1], 2), round(c[0], 2))
                if key in seen: continue
                full = list(start)
                for k, v in zip(i, c): full[k] = v
                tested += 1; tries += 1
                if straight_hit(check, start, full) is None:
                    seen.add(key); kept.append((r, h, c))
                if len(kept) >= KEEP or tries >= most: break
            if len(kept) >= 3: break
        kept.sort(key=lambda t: t[0])
        fallback = found[:8]
        per_arm[arm] = {"free": len(found), "kept": kept, "tested": tested, "fallback": fallback}
    result = {"bar": bar, "serial": serial, "names": names, "start": start, "home": home, "base": base,
              "scene": scene, "urdf": str(urdf), "retreat_note": retreat_note, "start_hit": start_hit,
              "free_per_arm": {a: per_arm[a]["free"] for a in ARMS},
              "straight_per_arm": {a: len(per_arm[a]["kept"]) for a in ARMS}}
    def measure(q):
        j = {**robot.joints, **dict(zip(names, q))}
        r = [reach(urdf, base, j, arm) for arm in ARMS]
        return {"reach_m": [round(x[0], 3) for x in r], "height_m": round(max(x[1] for x in r), 3)}
    result["start_measure"] = measure(start); result["home_measure"] = measure(home)
    hh = straight_hit(check, start, home)
    result["home_free"] = check(home) is None
    result["home_straight"] = hh is None
    result["home_straight_hit"] = hh
    combos = []
    for (rl, hl, cl), (rr, hr, cr) in itertools.product(per_arm[ARMS[0]]["kept"], per_arm[ARMS[1]]["kept"]):
        full = list(start)
        for k, v in zip(idx[ARMS[0]], cl): full[k] = v
        for k, v in zip(idx[ARMS[1]], cr): full[k] = v
        combos.append((max(rl, rr), rl + rr, tuple(full)))
    combos.sort(key=lambda t: (t[0], t[1]))
    chosen = None; how = "none"; tried = 0; free_pairs = []
    for _mx, _sum, q in combos:
        if check(q) is not None:
            continue
        free_pairs.append(q); tried += 1
        if straight_hit(check, start, q) is None:
            chosen, how = q, "straight"; break
        if tried >= 40: break
    if chosen is None:
        # No pair by a straight move: the most compact free pairs, each with one arm search.
        for (rl, hl, cl), (rr, hr, cr) in itertools.product(per_arm[ARMS[0]]["fallback"], per_arm[ARMS[1]]["fallback"]):
            full = list(start)
            for k, v in zip(idx[ARMS[0]], cl): full[k] = v
            for k, v in zip(idx[ARMS[1]], cr): full[k] = v
            if check(tuple(full)) is None and tuple(full) not in free_pairs:
                free_pairs.append(tuple(full))
        for q in free_pairs[:2]:
            r = planner.plan_arms(mirror, scene, ARMS, q, threading.Event(), 20.0); mirror.sync(scene)
            if r.path is not None:
                chosen, how = q, f"search ({r.seconds:.0f} s plan, {r.path.duration:.0f} s motion)"; break
        if chosen is None and free_pairs:
            chosen, how = free_pairs[0], "free, but no path found (no straight move; 2 searches of 20 s)"
    result["stow"] = chosen; result["how"] = how; result["free_pairs_tried"] = tried
    if chosen is not None:
        result["stow_measure"] = measure(chosen)
        result["stow_turn_deg"] = round(math.degrees(max(abs(a - b) for a, b in zip(start, chosen))))
    result["home_turn_deg"] = round(math.degrees(max(abs(a - b) for a, b in zip(start, home))))
    result["seconds"] = round(time.time() - began, 1)
    return result


def line(r):
    s = r.get("stow_measure"); h = r["home_measure"]; st = r["start_measure"]
    return (f"{r['bar']:5s} start reach L/R {st['reach_m'][0]:.2f}/{st['reach_m'][1]:.2f} | home {h['reach_m'][0]:.2f}/{h['reach_m'][1]:.2f}"
            f" turn {r['home_turn_deg']:3d} deg straight {'yes' if r['home_straight'] else 'no '} | "
            + (f"stow {s['reach_m'][0]:.2f}/{s['reach_m'][1]:.2f} turn {r['stow_turn_deg']:3d} deg, {r['how']}" if s else f"NO STOW ({r['how']}; free per arm {r['free_per_arm']}, straight per arm {r['straight_per_arm']})")
            + f" | {r['seconds']} s")


if __name__ == "__main__":
    loaded, robots = load()
    order = [i[:-2] for i in json.load(open(PROC / "process.json"))["schedule"] if isinstance(i, str) and i.endswith("_R")]
    args = sys.argv[1:]
    name = "stow_study.pkl"
    if args and args[0] == "--out":
        name, args = args[1], args[2:]
    bars = args or order
    out = OUT / name
    done = pickle.load(open(out, "rb")) if out.exists() else {}
    for bar in bars:
        if bar in done:
            continue
        try:
            done[bar] = study(loaded, robots, bar); print(line(done[bar]), flush=True)
        except Exception as error:
            import traceback; traceback.print_exc(); print(f"{bar}: FAILED {type(error).__name__}: {error}", flush=True)
        pickle.dump(done, open(out, "wb"))
