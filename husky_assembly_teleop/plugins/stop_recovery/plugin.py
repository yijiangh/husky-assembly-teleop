"""
The Stop recovery tab: every robot's last rest poses, and a slow move back to the one picked.

After an e-stop or a protective stop the arms sag on their brakes; an arm that held a bar then pushes on it. Once the
robot runs again, moving it back to its pose from before the stop takes that load off. The tab offers the newest poses
per robot and shows how far each arm is from the one picked, and how far its force is off from its force then.

* Picked by default: the newest pose a Go back did not end at, so a Go back held halfway never hides the pose it aimed
  for. Older poses (a robot that stopped again before it went back) are a pick away.
* Go back asks first and acts on its second press. It sends one slow joint move (both arms together on a two-arm
  robot) under the robot's lease, waits until the joints arrive, and holds the robot as soon as an arm's force goes
  FORCE_RISE further off its force then. Forces are compared as vectors, raw: the sensor's offset and the tool's weight
  cancel out, as long as nobody zeroes the sensor in between.
* ! It never touches a tool, and is refused for more than MAX_JOINT_STEP or MAX_TCP_STEP: farther is a job for the arm
  planner. No collision check: within a sag it is not needed, and a gripper around a bar would always fail it.
* A robot that runs again after a stop seen by this monitor gets a window beside the main panel with the same controls
  (`Popup`), until Done, or until it rests somewhere else than a Go back left it (recovered some other way).
* ! Back from a stop, a robot resting within ARRIVED of where it stood when it ran again was not moved (an arm twitches
  as its program starts): no new pose, and the window stays. Joints that jump when they are heard again after a
  silence (a sag while the driver was down) are no motion either.
* A ghost in its own colour shows the arms at the pose picked, while the robot is in the window, moves back, or its
  controls were used last; hidden once the arms are there, and while another plugin's ghosts were used last.
"""

from __future__ import annotations

import asyncio
from datetime import datetime

import numpy as np
import viser

from ...colors import rgb
from ...config import robot_name, short_serial
from ...plugin_api.context import PluginContext
from ...plugin_api.plugin import HuskyPlugin, register
from ...robot_interface.arm import (JOINT_STATE_MAX_AGE, SCALED_JOINT_TRAJECTORY_CONTROLLER, STILL_AFTER, ArmInterface,
                                    joint_move)
from ...robot_interface.refusal import newest_reason
from ...robot_interface.robot import HuskyRobotInterface, MultiArmGoal
from ...robot_interface.soft_stop import MotionRefused
from ...shared.assembly_planning.joints import arm_joint_names
from ...shared.execution.force_sensors import FT_SETTLE
from ...shared.guide.panel import set_changed
from ...ui.ghost import RecentUse, RobotGhost, robot_ghosts
from ...ui.popup import Popup
from ...ui.second_press import SecondPress, show_waiting
from ...ui.style import (BUSY, FAIL, INFO, NONE, OK, SECTION_CTRL, block, chip, chip_line, note_line, section, values,
                         wrapped)
from .pose_log import SAME_POSE, ArmPose, PoseLog, RobotPose, Stop, append_lines

#: Poses offered per robot, newest first.
SHOWN = 5
#: Largest move Go back makes: per joint, radians, and of tool0, metres. A sag is far less.
MAX_JOINT_STEP = np.radians(3.0)
MAX_TCP_STEP = 0.02
#: How slowly it moves: peak joint speed, rad/s, and the shortest move, seconds.
MAX_SPEED = np.radians(2.0)
MIN_DURATION = 8.0
#: The robot is held once an arm's force is this much further off its force then than when the move started, newtons.
FORCE_RISE = 5.0
#: Arrived: every joint this close to the pose, radians.
ARRIVED = np.radians(0.05)
#: How long to wait for the arms to arrive: this many times the move's duration, plus ARRIVAL_SLACK seconds (a pendant
#: speed slider below 100 % slows the move).
ARRIVAL_FACTOR, ARRIVAL_SLACK = 2.0, 5.0
#: Seconds after arriving to wait for the arms to settle before reporting.
SETTLE = 1.0
#: A move smaller than this on every joint, radians, is not worth sending: the arm is already there.
ALREADY_THERE = np.radians(0.01)
#: The labels of the button that moves back, the one that ends that move, and the window's that closes a robot's part.
GO_BACK, CANCEL, DONE = "Go back", "Cancel", "Done"

GUIDE = (
    "1. Never zero the force sensor, touch the gripper or restart the robot's launch: the gripper would let go.",
    "2. E-stop: release it, pendant ON, then START. Protective stop: Unlock in Health. Wait for “running”.",
    "3. Check the ghost, distance and force for the pose picked, then Go back twice (pendant speed slider 100 %).",
    "4. Go on once each force is back near 0 N off.",
)


def popup_intro(serial: str) -> str:
    """The window's text for one robot: what happened and what to do, naming it."""
    name = robot_name(serial)
    return (f"{name} runs again after a stop. Its ghost shows the pose before the stop. Check how far each arm is "
            f"from it and how far its force is off, then Go back twice (pendant speed slider 100 %). Done once the "
            f"forces are near 0 N off. Do not zero {name}'s force sensor or touch its gripper.")


def arm_force(arm: ArmInterface) -> np.ndarray | None:
    """An arm's measured force (fx, fy, fz), newtons, raw; None if not reported."""
    wrench = arm.state.wrench
    return None if wrench is None else np.asarray(wrench, dtype=float)[:3]


def force_off(arm: ArmInterface, then: ArmPose) -> float | None:
    """How far an arm's force now is from its force at `then`, newtons; None if either is not known."""
    now = arm_force(arm)
    return None if now is None or then.force is None else float(np.linalg.norm(now - np.asarray(then.force)))


def arm_moving(arm: ArmInterface, now: float) -> bool:
    """Whether an arm moved, even slightly, within the last STILL_AFTER seconds."""
    moved = arm.state.last_slight_motion_time
    return moved is not None and now - moved < STILL_AFTER


def running(robot: HuskyRobotInterface) -> bool:
    """Whether every arm of a robot runs: the safety sync calls it operational."""
    return bool(robot.arms) and all(arm.state.operational for arm in robot.arms.values())


def heard(robot: HuskyRobotInterface, now: float) -> bool:
    """Whether every arm's joints were measured within JOINT_STATE_MAX_AGE: a silent arm may stand elsewhere by now."""
    times = (arm.state.last_update_time for arm in robot.arms.values())
    return all(time is not None and now - time <= JOINT_STATE_MAX_AGE for time in times)


def simulated(robot: HuskyRobotInterface) -> bool:
    """Whether a robot's arms run on fake hardware."""
    return any(arm.simulation is not None for arm in robot.arms.values())


def _vector(values) -> tuple[float, ...] | None:
    return None if values is None else tuple(float(value) for value in values)


def arm_pose(arm: ArmInterface) -> ArmPose | None:
    """An arm's pose now, or None before its six joints are known."""
    joints = arm.joint_vector()
    return None if joints is None else ArmPose(_vector(joints), _vector(arm.state.tcp_position),
                                               _vector(arm_force(arm)))


def distance(arm: ArmInterface, target: ArmPose) -> tuple[float | None, float | None]:
    """How far an arm is from `target`: largest joint step, radians, and tool0, metres (None where unknown)."""
    joints = arm.joint_vector()
    step = None if joints is None else float(np.max(np.abs(np.asarray(target.joints) - joints)))
    tcp = arm.state.tcp_position
    gap = None if tcp is None or target.tcp is None else float(np.linalg.norm(np.asarray(target.tcp) - tcp))
    return step, gap


def away_text(arm: ArmInterface, target: ArmPose) -> str:
    """How far an arm is from `target`, for people: its largest joint step and its tool0 gap."""
    step, gap = distance(arm, target)
    return ("? °" if step is None else f"{np.degrees(step):.2f}°") + ("" if gap is None else f" / {gap * 1000:.1f} mm")


def _newtons(value: float | None) -> str:
    return "  —  " if value is None else f"{value:5.1f}"


@register
class StopRecoveryPlugin(HuskyPlugin):
    """Logs every robot's rest poses and moves a robot back to one after a stop."""

    name = "stop_recovery"
    hidden = True
    icon = viser.Icon.ARROW_BACK_UP

    def __init__(self):
        """Start with no poses; setup reads the day files."""
        self.log = PoseLog()
        #: Serial -> whether it moved while running since its last logged pose. At start, whether it runs: a robot that
        #: does not run yet (no status, or stopped and maybe sagging) logs nothing until it really moves.
        self._moved_running: dict[str, bool] = {}
        #: Serial -> whether it ran at the last tick, to log a stop once.
        self._was_running: dict[str, bool] = {}
        #: Serial -> ROS time it last started running, or its joints were last heard again after a silence; motion
        #: before then (a sag while stopped or unheard) never counts.
        self._running_since: dict[str, float] = {}
        #: Serial -> whether its joints were heard at the last tick (`heard`).
        self._was_heard: dict[str, bool] = {}
        #: Serial -> ROS time its last rest was judged: its pose logged, or found where it came back from a stop.
        self._logged_at: dict[str, float] = {}
        #: Serial -> each arm where the robot stood when it ran again after a stop; None until its joints are heard.
        self._came_back: dict[str, dict[str, ArmPose] | None] = {}
        #: Serials whose next logged pose is where a Go back ended.
        self._ended_go_back: set[str] = set()
        #: Serial -> the move back running, if any.
        self._moves: dict[str, asyncio.Task] = {}
        #: Serial -> the message under its buttons, and its colour.
        self._messages: dict[str, tuple[str, str]] = {}
        self._press = SecondPress()
        self._writer: asyncio.Task | None = None
        #: Serial -> its controls in the tab, which hold the pick and its options; and in the window.
        self._widgets: dict[str, dict] = {}
        self._popup_widgets: dict[str, dict] = {}
        #: Serial -> its folder in the window, and the pick last copied into the window's dropdown.
        self._popup_folders: dict[str, viser.GuiFolderHandle] = {}
        self._mirrored: dict[str, str] = {}
        #: Serials stopped while this monitor watched, and those whose window part shows (running again since).
        self._stopped: set[str] = set()
        self._asking: set[str] = set()
        self._popup: Popup | None = None
        #: Serial -> the ghost of its arms at the pose picked; the robot whose controls were used last; and whether
        #: this plugin's ghosts were used last of all plugins' (`RecentUse`).
        self._ghosts: dict[str, RobotGhost] = {}
        self._focus: str | None = None
        self._used = RecentUse(0.0)

    # --- --- --- --- --- SETUP --- --- --- --- ---

    def setup(self, ctx: PluginContext) -> None:
        """Read today's and yesterday's poses, then build a block per robot with arms under the guide."""
        robots = {serial: robot for serial, robot in ctx.world.robots.items() if robot.arms}
        self.log.load(datetime.now(), robots)
        with ctx.view.ui() as gui:
            gui.add_html(block(wrapped(*GUIDE)))
            if not robots:
                gui.add_html(block(chip("no arms", NONE, "start the monitor with robots that have arms")))
            for serial, robot in robots.items():
                gui.add_html(section(f"{robot_name(serial)} ({short_serial(serial)})", SECTION_CTRL,
                                     ", ".join(robot.arms)))
                self._widgets[serial] = {**self._controls(ctx, gui, serial, popup=False), "options": {},
                                         "default": None, "afresh": False}
                self._moved_running[serial] = self._was_running[serial] = running(robot)
                self._was_heard[serial] = True
                self._running_since[serial] = float("-inf")
        if not robots:
            return
        self._ghosts = robot_ghosts(ctx, [robot.config for robot in robots.values()], "before_stop")
        self._popup = Popup(ctx.view, "Back from a stop", viser.Icon.ARROW_BACK_UP)
        with self._popup.body() as gui:
            for serial, robot in robots.items():
                folder = gui.add_folder(f"{robot_name(serial)} ({short_serial(serial)})", visible=False)
                with folder:
                    gui.add_html(block(wrapped(popup_intro(serial))))
                    self._popup_widgets[serial] = self._controls(ctx, gui, serial, popup=True)
                self._popup_folders[serial] = folder

    def _controls(self, ctx: PluginContext, gui: viser.GuiApi, serial: str, popup: bool) -> dict:
        """One robot's state, pose pick, distances, buttons and message; in the window also Done.

        The tab's dropdown holds the pick; the window's hands an operator's pick to it.
        """
        status = gui.add_html("")
        pick = gui.add_dropdown("Pose", ("no pose yet",), initial_value="no pose yet")
        readout = gui.add_html("")
        go = gui.add_button(GO_BACK, hint=f"Moves {robot_name(serial)} slowly back to the pose picked. "
                                          f"{self._press.hint}")
        cancel = gui.add_button(CANCEL, color=rgb(FAIL), icon=viser.Icon.PLAYER_STOP,
                                hint="Ends Go back and holds the robot where it is; other robots carry on.")
        if not popup:
            pick.on_update(ctx.defer_value(f"stop recovery pick {serial}", lambda _value: self._use(serial),
                                           operator_only=True))
        if popup:
            done = gui.add_button(DONE, hint="Closes this robot's part of the window; the Stop recovery tab keeps "
                                             "its poses and buttons.")
            done.on_click(ctx.defer(f"stop recovery done {serial}", lambda: self._done(serial)))
            pick.on_update(ctx.defer_value(f"stop recovery pick {serial}",
                                           lambda value: self._pick_from_popup(serial, value), operator_only=True))
        message = gui.add_html("")
        go.on_click(ctx.defer(f"go back {serial}", lambda: self._go_back(ctx, serial)))
        cancel.on_click(ctx.defer(f"cancel go back {serial}", lambda: self._cancel(ctx, serial)))
        widgets = {"status": status, "pick": pick, "readout": readout, "go": go, "message": message}
        return {**widgets, "done": done} if popup else widgets

    def _pick_from_popup(self, serial: str, value: object) -> None:
        """An operator's pick in the window: the tab's dropdown holds it."""
        self._use(serial)
        if value in self._widgets[serial]["options"]:
            self._widgets[serial]["pick"].value = self._mirrored[serial] = value

    def _use(self, serial: str) -> None:
        """The operator used this robot's controls, or its window part opened: show its ghost."""
        self._focus = serial
        self._used.touch()

    def _done(self, serial: str) -> None:
        """Close a robot's part of the window (intent); not while it moves back."""
        if self._moving_back(serial):
            self._say(serial, "Moving back: Cancel it first, or wait until it is back", FAIL)
            return
        self._asking.discard(serial)

    # --- --- --- --- --- LOGGING --- --- --- --- ---

    def update(self, ctx: PluginContext) -> None:
        """Log each robot's rest pose after it moved while running, and each stop; write new lines in the background."""
        now = ctx.now()
        for serial in self._widgets:
            robot = ctx.world.robots[serial]
            runs = running(robot)
            if runs and not self._was_running[serial]:
                self._running_since[serial] = now
                # * A Go back the stop cut short: where the robot rests next is no longer where that ended.
                self._ended_go_back.discard(serial)
                if serial in self._stopped:
                    self._asking.add(serial)
                    self._came_back[serial] = None
                    self._use(serial)
            if self._was_running[serial] and not runs:
                self._log_stop(ctx, serial, robot)
                self._stopped.add(serial)
                # * A new stop starts afresh: the pose before it picked, no message of the last one.
                self._widgets[serial]["afresh"] = True
                if not self._moving_back(serial):
                    self._messages.pop(serial, None)
                # ! Motion seen just before the stop was reported may be the sag itself: forget it.
                self._moved_running[serial] = False
            self._was_running[serial] = runs
            # ! Joints heard again after a silence may jump (a sag while the driver was down): not motion while running.
            now_heard = heard(robot, now)
            if not (now_heard and self._was_heard[serial]):
                jumped = (arm.state.last_slight_motion_time for arm in robot.arms.values())
                self._running_since[serial] = max([now, *(time for time in jumped if time is not None)])
            self._was_heard[serial] = now_heard
            # * Where a robot back from a stop stands, taken once it runs and its joints are heard.
            if runs and now_heard and self._came_back.get(serial, {}) is None:
                arms = {name: arm_pose(arm) for name, arm in robot.arms.items()}
                self._came_back[serial] = arms if all(pose is not None for pose in arms.values()) else None
            moving = any(arm_moving(arm, now) for arm in robot.arms.values())
            # * Only motion since it runs again and since its last pose counts.
            since = max(self._running_since[serial], self._logged_at.get(serial, float("-inf")))
            moved = (arm.state.last_slight_motion_time for arm in robot.arms.values())
            if runs and any(time is not None and time > since for time in moved):
                self._moved_running[serial] = True
            if runs and not moving and self._moved_running[serial] and not self._moving_back(serial):
                arms = {name: arm_pose(arm) for name, arm in robot.arms.items()}
                if self._where_it_came_back(serial, robot):
                    # ! Not moved, only twitched: no new pose, and the window stays.
                    self._moved_running[serial], self._logged_at[serial] = False, now
                elif all(pose is not None for pose in arms.values()):
                    # * Not logged when it is the newest pose again (a Go back that ended on it): the mark goes too.
                    self.log.add_pose(RobotPose(serial, now, datetime.now().isoformat(timespec="seconds"),
                                                simulated(robot), arms, go_back=serial in self._ended_go_back))
                    self._moved_running[serial], self._logged_at[serial] = False, now
                    # * Resting somewhere a Go back did not leave it: recovered some other way, the window is done.
                    if serial not in self._ended_go_back:
                        self._asking.discard(serial)
                    self._ended_go_back.discard(serial)
                    self._came_back.pop(serial, None)
            elif runs and not moving and serial not in self._asking and not self._moving_back(serial):
                self._log_after_zero(serial, robot, now)
        # * Here, not in draw: draw is skipped while the panels are paused, and the window must still open.
        self._show_popup()
        if self.log.unwritten and (self._writer is None or self._writer.done()):
            lines, path = self.log.take_unwritten(), self.log.day_file(datetime.now())
            self._writer = ctx.spawn("stop recovery log", self._write(ctx, path, lines), survives_soft_stop=True)

    def _where_it_came_back(self, serial: str, robot: HuskyRobotInterface) -> bool:
        """Whether a robot back from a stop stands within ARRIVED of where it ran again, no Go back in between."""
        back = self._came_back.get(serial)
        if back is None or serial in self._ended_go_back:
            return False
        steps = [distance(arm, back[name])[0] for name, arm in robot.arms.items()]
        return all(step is not None and step <= ARRIVED for step in steps)

    def _log_after_zero(self, serial: str, robot: HuskyRobotInterface, now: float) -> None:
        """Log the newest rest pose again once its force sensors were zeroed there: a force before it says nothing now.

        ! Never a new place: only a robot still at that pose, and none back from a stop (a zero then hides its pull).
        """
        zeros = [arm.state.ft_zero_time for arm in robot.arms.values() if arm.state.ft_zero_time is not None]
        zeroed = max(zeros, default=float("-inf"))
        if zeroed <= self._logged_at.get(serial, float("-inf")) or now - zeroed < FT_SETTLE:
            return
        arms = {name: arm_pose(arm) for name, arm in robot.arms.items()}
        if all(pose is not None for pose in arms.values()):
            newest = next(iter(self.log.last(serial, 1, simulated(robot))), None)
            self.log.add_pose(RobotPose(serial, now, datetime.now().isoformat(timespec="seconds"), simulated(robot),
                                        arms, go_back=newest is not None and newest.go_back), again=True)
            self._logged_at[serial] = now

    def _log_stop(self, ctx: PluginContext, serial: str, robot: HuskyRobotInterface) -> None:
        """Log a robot stopping, with what the sync says and each arm's force."""
        reason = next((arm.state.problem for arm in robot.arms.values() if arm.state.problem), "not operational")
        stop = Stop(serial, ctx.now(), datetime.now().isoformat(timespec="seconds"), simulated(robot), reason,
                    {name: _vector(arm_force(arm)) for name, arm in robot.arms.items()})
        self.log.add_stop(stop)
        ctx.log_warn(f"{robot_name(serial)} stopped ({reason}); its pose before is in Stop recovery")

    async def _write(self, ctx: PluginContext, path, lines: list[str]) -> None:
        """Append lines to the day file on a thread; a failure is logged and the lines are lost."""
        try:
            await ctx.run_in_thread(append_lines, path, lines)
        except OSError as error:
            ctx.log_warn(f"stop recovery: could not write {path}: {error}")

    # --- --- --- --- --- GO BACK --- --- --- --- ---

    def _moving_back(self, serial: str) -> bool:
        """Whether a Go back of this robot runs."""
        task = self._moves.get(serial)
        return task is not None and not task.done()

    def _picked(self, serial: str) -> RobotPose | None:
        """The pose picked for a robot, or None."""
        widgets = self._widgets[serial]
        return widgets["options"].get(widgets["pick"].value)

    def _say(self, serial: str, text: str, color: str = NONE) -> None:
        self._messages[serial] = (text, color)

    def _refuse(self, ctx: PluginContext, serial: str, reason: str) -> None:
        """Say and log why Go back did nothing."""
        ctx.log_info(f"{robot_name(serial)}: Go back refused: {reason}")
        self._say(serial, f"Go back refused: {reason}", FAIL)

    def _forget_press(self, serial: str) -> None:
        """Forget a first press of this robot's Go back; another robot's waits on."""
        if self._press.key.startswith(f"{serial} "):
            self._press.forget()

    def _go_back(self, ctx: PluginContext, serial: str) -> None:
        """Ask, then on the second press start moving the robot back to the pose picked (intent)."""
        self._use(serial)
        robot = ctx.world.robots[serial]
        target = self._picked(serial)
        refusal = self._refusal(ctx, serial, robot, target)
        if refusal:
            self._forget_press(serial)
            self._refuse(ctx, serial, refusal)
            return
        if not self._press.press(ctx.now(), f"{serial} {target.order}"):
            self._say(serial, f"Move {robot_name(serial)} back to {target.clock}? Press {GO_BACK} again.", BUSY)
            return
        self._moves[serial] = ctx.spawn(f"go back {serial}", self._move_back(ctx, serial, robot, target))

    def _refusal(self, ctx: PluginContext, serial: str, robot: HuskyRobotInterface,
                 target: RobotPose | None) -> str:
        """Why Go back may not start now, or ""."""
        if target is None:
            return "no pose picked"
        if self._moving_back(serial):
            return "it is already moving back"
        if robot.soft_stopped:
            return "the robot is soft stopped; press Resume first"
        if set(target.arms) != set(robot.arms):
            return f"the pose has arms {sorted(target.arms)}, the robot {sorted(robot.arms)}"
        if any(arm_moving(arm, ctx.now()) for arm in robot.arms.values()):
            return "an arm is moving; wait until it stands"
        steps = []
        for name, arm in robot.arms.items():
            problem = arm.safety_problem()
            if problem:
                return f"{name}: {problem}"
            if not arm.controllers.is_active(SCALED_JOINT_TRAJECTORY_CONTROLLER):
                return f"{name} is not under the joint controller: Control › {name} › Controller: Joint"
            if force_off(arm, target.arms[name]) is None:
                return f"{name} has no force reading, now or then: the move could not be watched"
            step, gap = distance(arm, target.arms[name])
            if step is None:
                return f"{name}: no joint state"
            if step > MAX_JOINT_STEP:
                return f"{name} is {np.degrees(step):.1f}° away (at most {np.degrees(MAX_JOINT_STEP):.0f}°): " \
                       f"use the arm planner"
            if gap is not None and gap > MAX_TCP_STEP:
                return f"{name}'s tool0 is {gap * 1000:.0f} mm away (at most {MAX_TCP_STEP * 1000:.0f} mm): " \
                       f"use the arm planner"
            steps.append(step)
        if max(steps) < ALREADY_THERE:
            return f"already at {target.clock}"
        return ""

    async def _move_back(self, ctx: PluginContext, serial: str, robot: HuskyRobotInterface,
                         target: RobotPose) -> None:
        """Send one slow joint move to `target` under the lease, hold on a force rise, report once arrived."""
        arms = robot.arms
        try:
            with ctx.lease_robots([serial], "stop recovery"):
                starts = {name: arm.joint_vector() for name, arm in arms.items()}
                goals = {name: np.asarray(target.arms[name].joints) for name in arms}
                duration = max(joint_move(starts[name], goals[name], MAX_SPEED, MIN_DURATION)[2] for name in arms)
                moves = {name: joint_move(starts[name], goals[name], MAX_SPEED, duration) for name in arms}
                if len(arms) == 2:
                    sent = robot.send_multi_arm_trajectory({name: move[0] for name, move in moves.items()}, duration,
                                                           {name: move[1] for name, move in moves.items()})
                else:
                    (name, arm), = arms.items()
                    sent = arm.send_joint_trajectory(moves[name][0], duration, moves[name][1])
                if not sent:
                    self._refuse(ctx, serial, newest_reason(robot, *arms.values()))
                    return
                # * The arm relay's answers to a two-arm move, arriving while it is watched; None otherwise.
                goal = robot.multi_arm_goal if len(arms) == 2 else None
                off = {name: force_off(arm, target.arms[name]) for name, arm in arms.items()}
                away = ", ".join(f"{name} {away_text(arm, target.arms[name])}, force off "
                                 f"{_newtons(off[name]).strip()} N" for name, arm in arms.items())
                ctx.log_info(f"{robot_name(serial)}: moving back to {target.clock} over {duration:.0f} s; {away}")
                self._say(serial, f"Moving back to {target.clock} ({duration:.0f} s)…", BUSY)
                try:
                    if not await self._watch(ctx, serial, robot, target, off, duration, goal):
                        return
                except asyncio.CancelledError:
                    self._hold(robot)
                    self._say(serial, "Go back cancelled (Cancel or Stop all): held where it is", NONE)
                    raise
                finally:
                    # * The next rest pose is where this Go back ended only if it moved the robot at all.
                    if running(robot) and any(np.max(np.abs(arm.joint_vector() - starts[name])) > SAME_POSE
                                              for name, arm in arms.items() if arm.joint_vector() is not None):
                        self._ended_go_back.add(serial)
        except MotionRefused as refused:
            self._refuse(ctx, serial, str(refused))
            return
        forces = ", ".join(f"{name} {_newtons(off[name]).strip()} → "
                           f"{_newtons(force_off(arm, target.arms[name])).strip()}" for name, arm in arms.items())
        ctx.log_info(f"{robot_name(serial)}: back at {target.clock}; force off by {forces} N")
        self._say(serial, f"Back at {target.clock}. Force off by {forces} N", OK)

    async def _watch(self, ctx: PluginContext, serial: str, robot: HuskyRobotInterface, target: RobotPose,
                     off: dict[str, float], duration: float, goal: MultiArmGoal | None) -> bool:
        """Tick until the arms arrive and settle; hold on a force rise or a timeout. True once back.

        A move the arm relay refused (`goal`) ends at once, nothing held; one it cut short ends held.
        """
        start, arrived = ctx.now(), None
        while arrived is None or ctx.now() < arrived + SETTLE:
            await ctx.next_tick()
            if goal is not None and goal.refused:
                self._refuse(ctx, serial, f"the arm relay refused the move: {goal.message}")
                return False
            if goal is not None and goal.cut_short:
                self._hold(robot)
                text = f"Held: the arm relay stopped the move: {goal.message}"
                ctx.log_warn(f"{robot_name(serial)}: {text}")
                self._say(serial, text, FAIL)
                return False
            for name, arm in robot.arms.items():
                now_off = force_off(arm, target.arms[name])
                if now_off is None or now_off > off[name] + FORCE_RISE:
                    self._hold(robot)
                    text = (f"Held: {name}'s force is {_newtons(now_off).strip()} N off its force then "
                            f"({_newtons(off[name]).strip()} N at the start); check what it holds")
                    ctx.log_warn(f"{robot_name(serial)}: {text}")
                    self._say(serial, text, FAIL)
                    return False
            steps = [distance(arm, target.arms[name])[0] for name, arm in robot.arms.items()]
            if arrived is None and all(step is not None and step <= ARRIVED for step in steps):
                arrived = ctx.now()
            if arrived is None and ctx.now() - start > ARRIVAL_FACTOR * duration + ARRIVAL_SLACK:
                self._hold(robot)
                away = max((step for step in steps if step is not None), default=float("nan"))
                text = (f"Not back after {ctx.now() - start:.0f} s, {np.degrees(away):.2f}° away: held. Is the "
                        f"pendant's speed slider at 100 %, or is the arm blocked?")
                ctx.log_warn(f"{robot_name(serial)}: {text}")
                self._say(serial, text, FAIL)
                return False
        return True

    @staticmethod
    def _hold(robot: HuskyRobotInterface) -> None:
        """Hold every arm of a robot where it is."""
        robot.hold()

    def _cancel(self, ctx: PluginContext, serial: str) -> None:
        """Hold the robot and cancel its move back (intent)."""
        self._forget_press(serial)
        task = self._moves.get(serial)
        if task is not None and not task.done():
            task.cancel()
        self._hold(ctx.world.robots[serial])
        self._say(serial, "Cancelled: held where it is", NONE)

    # --- --- --- --- --- DRAW --- --- --- --- ---

    def draw(self, ctx: PluginContext) -> None:
        """Show each robot's state, poses to pick, distances, forces and message; in the window too while it shows."""
        waiting = self._press.waiting(ctx.now())
        for serial, widgets in self._widgets.items():
            robot = ctx.world.robots[serial]
            self._draw_choices(serial, widgets, simulated(robot))
            self._draw_popup_choices(serial)
            target = self._picked(serial)
            stops = [stop for stop in self.log.stops.get(serial, []) if stop.sim == simulated(robot)]
            # * Two chips: the state now, and the stop the pose picked comes before, if any.
            last_stop = (chip(f"stop {stops[-1].clock}", INFO, stops[-1].reason)
                         if stops and target is not None and stops[-1].order > target.order else "")
            if self._moving_back(serial):
                state = chip("moving back", BUSY, "Go back runs; Cancel holds the robot")
            elif not running(robot):
                problem = next((arm.state.problem for arm in robot.arms.values() if arm.state.problem), "")
                state = chip("stopped", FAIL, problem or "not operational")
            else:
                state = chip("running", OK, "every arm is operational")
            readout = block(values(*self._readout(robot, target)))
            text, color = self._messages.get(serial, ("", NONE))
            shown = [widgets] + ([self._popup_widgets[serial]] if serial in self._asking else [])
            for view in shown:
                set_changed(view["status"], content=chip_line(state + last_stop))
                set_changed(view["readout"], content=readout)
                show_waiting(view["go"], waiting.startswith(f"{serial} "), GO_BACK, None)
                set_changed(view["message"], content=note_line(text, color))
            self._draw_ghost(ctx, serial, robot, target)

    def _draw_ghost(self, ctx: PluginContext, serial: str, robot: HuskyRobotInterface,
                    target: RobotPose | None) -> None:
        """Show the robot's arms at the pose picked while it is in the window, moves back or was used last."""
        ghost = self._ghosts.get(serial)
        if ghost is None:
            return
        wanted = serial in self._asking or self._moving_back(serial) or serial == self._focus
        there = target is None or all(
            step is not None and step <= ARRIVED
            for step in (distance(arm, target.arms[name])[0] if name in target.arms else None
                         for name, arm in robot.arms.items()))
        if not wanted or there or not self._used.active:
            ghost.hide()
            return
        joints = dict(ctx.kinematics.joints(serial))
        for name, pose in target.arms.items():
            joints.update(zip(arm_joint_names(name), pose.joints))
        ghost.show(ctx.kinematics.base_pose(serial), joints, parts=tuple(f"{name}_" for name in target.arms))

    def _show_popup(self) -> None:
        """Show the window with the robots back from a stop, or close it when none is."""
        if self._popup is None:
            return
        for serial, folder in self._popup_folders.items():
            if folder.visible != (serial in self._asking):
                folder.visible = serial in self._asking
        if self._asking:
            self._popup.show("")
        elif self._popup.is_open:
            self._popup.close()

    def _draw_popup_choices(self, serial: str) -> None:
        """Give the window's dropdown the tab's options and, when it changed, the tab's pick."""
        widgets, popup = self._widgets[serial], self._popup_widgets.get(serial)
        if popup is None:
            return
        options = tuple(widgets["options"]) or ("no pose yet",)
        if tuple(popup["pick"].options) != options:
            popup["pick"].options = options
            self._mirrored.pop(serial, None)
        if self._mirrored.get(serial) != widgets["pick"].value:
            popup["pick"].value = self._mirrored[serial] = widgets["pick"].value

    def _draw_choices(self, serial: str, widgets: dict, sim: bool) -> None:
        """Offer the newest SHOWN poses, newest first; when they change, pick the default unless one was picked."""
        poses = self.log.last(serial, SHOWN, sim)
        options = {}
        for index, pose in enumerate(poses):
            stop = self.log.stop_after(pose)
            label = pose.clock + (" · Go back ended" if pose.go_back else "")
            if stop is not None:
                label += f" · before stop {stop.clock}"
            if label in options:  # two poses in one second
                label += f" ({index + 1})"
            options[label] = pose
        if not options or (list(options) == list(widgets["options"]) and not widgets["afresh"]):
            return
        default = next((label for label, pose in options.items() if not pose.go_back), next(iter(options)))
        picked = widgets["pick"].value
        # * Keep the operator's own pick until the next stop; else the default.
        keep = picked in options and picked != widgets["default"] and not widgets["afresh"]
        widgets["options"], widgets["default"], widgets["afresh"] = options, default, False
        widgets["pick"].options = tuple(options)
        widgets["pick"].value = picked if keep else default

    @staticmethod
    def _readout(robot: HuskyRobotInterface, target: RobotPose | None) -> list[str]:
        """A line per arm: how far from the pose picked, and how far its force is off from its force then."""
        lines = []
        for name, arm in robot.arms.items():
            then = None if target is None else target.arms.get(name)
            step, gap = (None, None) if then is None else distance(arm, then)
            away = "     —      " if step is None else (
                f"{np.degrees(step):5.2f}° {'  — ' if gap is None else f'{gap * 1000:4.1f}'} mm")
            off = None if then is None else force_off(arm, then)
            lines.append(f"{name:<13} away {away}  force off {_newtons(off)} N")
        return lines
