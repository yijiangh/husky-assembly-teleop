"""Does a small fixed set of stow postures work for every bar? (offline, on stow_study.py's scenes)

Pool: per arm, every bar's own proposed stow posture (stow_study.py) and today's home. Pass 1 (`cover BAR ...`): for
each bar and arm, which pool postures are free in that bar's scene and reached by a straight joint move from the
retreat end, the other arm still. Pass 2 (`pick`): per arm the smallest set of pool postures covering the most bars
(greedy). Pass 3 (`pairs N`): with N postures per arm, per bar the most compact pair that is free and reached with
both arms moving together.
"""
import glob, itertools, json, math, pickle, sys, time
from pathlib import Path
import numpy as np
import stow_study as S
from scaffolding_assembly_core.ids import robot_id
from husky_assembly_teleop.shared.assembly_planning.joints import arm_joint_names
from husky_assembly_teleop.shared.planner.plan_margins import ARM_PLAN_MARGINS, mirror_parts, tool_arms

HERE = Path(__file__).resolve().parent


def study_data():
    data = {}
    for f in sorted(glob.glob(str(S.OUT / "part_*.pkl"))):
        data.update(pickle.load(open(f, "rb")))
    return data


def pool(data):
    """Per arm: distinct 6-joint postures, each with the bar it came from ("home" for today's)."""
    out = {arm: [] for arm in S.ARMS}
    any_bar = next(iter(data.values())); names = any_bar["names"]
    for arm in S.ARMS:
        i = [names.index(n) for n in arm_joint_names(arm)]
        seen = set()
        items = [("home", any_bar["home"])] + [(b, r["stow"]) for b, r in data.items() if r.get("stow") is not None]
        for label, q in items:
            p = tuple(round(float(q[k]), 4) for k in i)
            if p not in seen:
                seen.add(p); out[arm].append((label, p))
    return out


def checker(mirror, names, start):
    clamped = ARM_PLAN_MARGINS.clamped_at(mirror, names, start, start)
    pairs = clamped.pair_margins(mirror); parts = mirror_parts(mirror)
    for tool, prefix in tool_arms(mirror).items():
        for part in parts:
            if part.startswith(prefix):
                key = frozenset((tool, part)); pairs[key] = min(pairs.get(key, S.OWN_ARM), S.OWN_ARM)
    return mirror.search_check(names, clamped.default, pair_margins=pairs)


def setup(loaded, robots, bar):
    route, serial, _ = S.scene_at_home(loaded, robots, bar)
    mirror, names, scene = route.mirror, list(route.names), route.scene
    robot = scene.robots[robot_id(serial)]; mirror.sync(scene)
    start = tuple(float(robot.joints[n]) for n in names)
    return mirror, names, scene, robot, start, checker(mirror, names, start)


def cover(bars, tag):
    data = study_data(); postures = pool(data); loaded, robots = S.load()
    out = S.OUT / f"cover_{tag}.pkl"; done = pickle.load(open(out, "rb")) if out.exists() else {}
    for bar in bars:
        if bar in done: continue
        began = time.time()
        mirror, names, scene, robot, start, check = setup(loaded, robots, bar)
        res = {}
        for arm in S.ARMS:
            i = [names.index(n) for n in arm_joint_names(arm)]
            marks = []
            for label, p in postures[arm]:
                full = list(start)
                for k, v in zip(i, p): full[k] = v
                if check(tuple(full)) is not None: marks.append(0)
                else: marks.append(2 if S.straight_hit(check, start, full) is None else 1)
            res[arm] = marks
        done[bar] = res; pickle.dump(done, open(out, "wb"))
        print(bar, {arm: f"free {sum(m > 0 for m in res[arm])}, straight {sum(m == 2 for m in res[arm])} of {len(res[arm])}" for arm in S.ARMS}, f"{time.time() - began:.0f} s", flush=True)


def load_cover():
    done = {}
    for f in sorted(glob.glob(str(S.OUT / "cover_*.pkl"))): done.update(pickle.load(open(f, "rb")))
    return done


def greedy(done, arm, n_pool, level=2):
    bars = list(done); left = set(bars); chosen = []
    while left:
        best = max(range(n_pool), key=lambda p: sum(done[b][arm][p] >= level for b in left))
        gain = {b for b in left if done[b][arm][best] >= level}
        if not gain: break
        chosen.append((best, len(gain))); left -= gain
    return chosen, sorted(left)


def pick():
    data = study_data(); postures = pool(data); done = load_cover()
    print(len(done), "bars covered;", {a: len(postures[a]) for a in S.ARMS}, "pool postures per arm")
    result = {}
    for arm in S.ARMS:
        chosen, left = greedy(done, arm, len(postures[arm]))
        print(f"\n{arm}: greedy cover by a straight move")
        total = 0
        for rank, (p, gain) in enumerate(chosen, 1):
            total += gain; label, q = postures[arm][p]
            alone = sum(done[b][arm][p] == 2 for b in done)
            print(f"  {rank}. from {label:5s} [{' '.join(f'{math.degrees(v):+.0f}' for v in q)}] +{gain} bars (cumulative {total} of {len(done)}; alone it reaches {alone})")
        print("  not reached by any pool posture:", left or "none")
        home = sum(done[b][arm][0] == 2 for b in done)
        print(f"  today's home alone: straight for {home} of {len(done)} bars, free for {sum(done[b][arm][0] >= 1 for b in done)}")
        result[arm] = [p for p, _ in chosen]
    pickle.dump({"chosen": result, "pool": postures}, open(S.OUT / "fixed_pick.pkl", "wb"))


def pairs(n):
    sel = pickle.load(open(S.OUT / "fixed_pick.pkl", "rb")); postures = sel["pool"]; data = study_data()
    sets = {arm: [postures[arm][p] for p in sel["chosen"][arm][:n]] for arm in S.ARMS}
    loaded, robots = S.load(); out = {}
    bars = sys.argv[3:] or list(data)
    for bar in bars:
        mirror, names, scene, robot, start, check = setup(loaded, robots, bar)
        idx = {arm: [names.index(x) for x in arm_joint_names(arm)] for arm in S.ARMS}
        best = None; free_only = None
        for (ll, pl), (lr, pr) in itertools.product(sets[S.ARMS[0]], sets[S.ARMS[1]]):
            full = list(start)
            for k, v in zip(idx[S.ARMS[0]], pl): full[k] = v
            for k, v in zip(idx[S.ARMS[1]], pr): full[k] = v
            if check(tuple(full)) is not None: continue
            j = {**robot.joints, **dict(zip(names, full))}
            r = max(S.reach(robot.model.urdf, robot.base, j, arm)[0] for arm in S.ARMS)
            if S.straight_hit(check, start, full) is None:
                if best is None or r < best[0]: best = (r, ll, lr, tuple(full))
            elif free_only is None or r < free_only[0]: free_only = (r, ll, lr, tuple(full))
        out[bar] = {"straight": best, "free": free_only}
        print(bar, f"straight: stow of {best[1]} + {best[2]}, reach {best[0]:.2f} m" if best else ("free only, needs a search" if free_only else "NO pair of the set is free"), flush=True)
        pickle.dump(out, open(S.OUT / f"fixed_pairs_{n}_{bars[0]}.pkl", "wb"))


if __name__ == "__main__":
    if sys.argv[1] == "cover": cover(sys.argv[3:], sys.argv[2])
    elif sys.argv[1] == "pick": pick()
    elif sys.argv[1] == "pairs": pairs(int(sys.argv[2]))
