"""A small viser page for the proposed stow postures (stow_study.py's output): pick a bar, switch between the arms
after the retreat, the proposed stow and today's home, or slide along the straight joint move between them.

Usage: python3 stow_view.py [port]     (default 8110; open http://localhost:8110)
Nothing here talks to a robot or a simulation: it only draws saved scenes.
"""
import dataclasses, glob, json, math, pickle, sys, time
from pathlib import Path
import numpy as np
import viser
from scaffolding_assembly_core.geometry import Pose
from scaffolding_assembly_core.kinematics import link_pose, link_poses
from scaffolding_assembly_core.scene import Body, Scene, world_poses
from husky_assembly_teleop.ui.scene_view import SceneView

HERE = Path(__file__).resolve().parent
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8110
import stow_study as S
ORDER = [i[:-2] for i in json.load(open(S.PROC / "process.json"))["schedule"] if i.endswith("_R")]
CINDY, OTHER = (0.20, 0.45, 0.85, 1.0), (0.55, 0.55, 0.58, 1.0)
VIEWS = ("After retreat", "Proposed stow", "Today's home")

from husky_assembly_teleop.config import robot_config_from_serial
from scaffolding_assembly_core.ids import robot_id
DATA = S.DATA
MODELS = {robot_id(serial): robot_config_from_serial(serial, DATA).model for serial in ("a200-0804", "a200-0805", "a200-0806")}

data = {}
for f in sorted(glob.glob(str(S.OUT / "part_*.pkl"))) + sorted(glob.glob(str(S.OUT / "stow_study.pkl"))):
    data.update(pickle.load(open(f, "rb")))
bars = [b for b in ORDER if b in data]
try:
    night = {a["id"]: a for a in json.load(open(S.OUT / "timings_main_run.json"))["actions"]}
except Exception:
    night = {}


def last_night(bar):
    parts = (night.get(f"{bar}_R") or {}).get("parts", [])
    home = next((p for p in parts if "home" in p.get("label", "")), None)
    return home.get("outcome", "?") if home else "not in the timings"


def scene_for(result, joints):
    """The saved scene with Cindy's arms at `joints`, the robots' links added as bodies, world poses resolved."""
    scene = result["scene"]; rid = next(r for r in scene.robots if r.endswith(result["serial"]))
    # ! The saved robots name URDF files of the study's processes, gone with them: this process's own models.
    robots = {name: dataclasses.replace(robot, model=MODELS[name]) for name, robot in scene.robots.items()}
    robots[rid] = dataclasses.replace(robots[rid], joints={**robots[rid].joints, **dict(zip(result["names"], joints))})
    bodies = dict(scene.bodies)
    for name, robot in robots.items():
        geometry = robot.model.link_geometry
        poses = link_poses(robot.model.urdf, robot.base, robot.joints, list(geometry))
        for link, shape in geometry.items():
            bodies[f"view/{name}/{link}"] = Body(f"view/{name}/{link}", shape, poses[link],
                                                 color=CINDY if name == rid else OTHER)
    poses = world_poses(bodies, robots, lambda robot, link: link_pose(robot.model.urdf, robot.base, robot.joints, link))
    return Scene(bodies={k: v for k, v in bodies.items() if k in poses}, world_poses=poses, robots=robots), robots[rid]


server = viser.ViserServer(port=PORT, verbose=False)
view = SceneView(server, build_budget=100000)
server.scene.set_up_direction("+z")
server.gui.configure_theme(control_width="large")
gui = server.gui
gui.add_markdown("**Proposed stow postures** after each bar's retreat, from the 8 Dec night run. Offline study: nothing "
                 "here was run on a robot or in the simulator.")
bar_pick = gui.add_dropdown("Bar", tuple(bars), initial_value=bars[0])
step = gui.add_button_group("Bar", ("Previous", "Next"))
view_pick = gui.add_button_group("Show", VIEWS)
slide = gui.add_slider("Retreat end to stow", 0.0, 1.0, 0.01, 1.0, hint="Along the straight joint move from the arms after the retreat (0) to the proposed stow (1).")
info = gui.add_markdown("")
table = gui.add_markdown("")
state = {"view": VIEWS[1]}


def fmt(m):
    return f"{m['reach_m'][0]:.2f} / {m['reach_m'][1]:.2f} m, top {m['height_m']:.2f} m" if m else "n/a"


def draw():
    r = data[bar_pick.value]; start, home, stow = np.array(r["start"]), np.array(r["home"]), r.get("stow")
    if state["view"] == VIEWS[0]:
        q = start
    elif state["view"] == VIEWS[2]:
        q = home
    else:
        q = start if stow is None else start + (np.array(stow) - start) * slide.value
    scene, cindy = scene_for(r, [float(v) for v in q])
    with server.atomic():
        view.sync(scene)
    deg = lambda v: " ".join(f"{math.degrees(x):+.0f}" for x in v)
    lines = [f"### {r['bar']}: {state['view']}",
             f"**Proposed stow:** {('reached by ' + r['how']) if stow is not None and not r['how'].startswith('free') else ('none found' if stow is None else r['how'])}",
             f"- reach from the base centre, left / right: after retreat {fmt(r['start_measure'])}; stow {fmt(r.get('stow_measure'))}; today's home {fmt(r['home_measure'])}",
             f"- largest joint turn from the retreat end: stow {r.get('stow_turn_deg', 'n/a')}°, today's home {r['home_turn_deg']}°",
             f"- today's home by a straight joint move: {'clear' if r['home_straight'] else 'blocked'}" + ("" if r["home_straight"] or not r["home_straight_hit"] else f" ({' vs '.join(x.split('/')[-1] for x in r['home_straight_hit'][0])} at {100 * r['home_straight_hit'][1]:.0f} %)"),
             f"- last night's home move: {last_night(r['bar'])}",
             f"- candidates free per arm: {r['free_per_arm']['left_ur_arm']} left, {r['free_per_arm']['right_ur_arm']} right; reached straight: {r['straight_per_arm']['left_ur_arm']} left, {r['straight_per_arm']['right_ur_arm']} right",
             "", "Joints, degrees (left arm, then right: pan, lift, elbow, wrist 1, 2, 3):",
             f"- after retreat: `{deg(start[:6])} | {deg(start[6:])}`",
             f"- stow: `{deg(stow[:6]) + ' | ' + deg(stow[6:]) if stow is not None else 'n/a'}`",
             f"- today's home: `{deg(home[:6])} | {deg(home[6:])}`"]
    info.content = "\n".join(lines)


def overview():
    rows = ["| Bar | Stow | Reach L / R (m) | Turn | Home turn | Last night's home |", "|---|---|---|---|---|---|"]
    for b in bars:
        r = data[b]; s = r.get("stow_measure")
        how = "none" if r.get("stow") is None else ("straight" if r["how"] == "straight" else ("search" if r["how"].startswith("search") else "no path"))
        reach = "%.2f / %.2f" % tuple(s["reach_m"]) if s else "-"
        rows.append(f"| {b} | {how} | {reach} | {r.get('stow_turn_deg', '-')}° | {r['home_turn_deg']}° | {last_night(b)} |")
    count = lambda k: sum(1 for b in bars if (data[b].get('stow') is not None) and data[b]['how'].startswith(k))
    table.content = (f"**All {len(bars)} bars:** stow by a straight move {count('straight')}, by a search {count('search')}, "
                     f"free but no path {count('free')}, none {sum(1 for b in bars if data[b].get('stow') is None)}.\n\n" + "\n".join(rows))


@bar_pick.on_update
def _(_event): draw()


@slide.on_update
def _(_event):
    state["view"] = VIEWS[1]; draw()


@view_pick.on_click
def _(event):
    state["view"] = event.target.value; draw()


@step.on_click
def _(event):
    i = bars.index(bar_pick.value) + (1 if event.target.value == "Next" else -1)
    bar_pick.value = bars[i % len(bars)]; draw()


overview(); draw()
print(f"stow viewer: {len(bars)} bars, http://localhost:{PORT}", flush=True)
while True:
    time.sleep(1.0)
