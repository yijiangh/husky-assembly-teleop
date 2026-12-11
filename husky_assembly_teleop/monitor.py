"""
The ROS2 node that owns everything and runs the tick.

It owns the world state, kinematics, scene, viser server and robot interfaces, drives each plugin, and
is where the tick order is written down.

! No feature code here: every experiment, panel and diagnostic is a plugin.
"""

from __future__ import annotations

import asyncio
import gc
import math
import signal
import sys
import time
import traceback
from contextlib import contextmanager
from dataclasses import dataclass, replace

import rclpy
from rclpy.executors import SingleThreadedExecutor, TimeoutException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.impl.rcutils_logger import RcutilsLogger
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from .plugin_api.concurrency import TickTimer
from .plugin_api.console_log import ROBOTS, RUNTIME, TICKS, ConsoleLog, ConsoleLogger
from .config import ConfigError, MonitorConfig, config_from_ros_parameters
from .plugin_api.context import PluginContext
from scaffolding_assembly_core.geometry import Geometry
from .world.clearance import (TRIPS_KEPT, WATCH_EVERY, Clearance, ClearanceChecker, ClearanceTrip, ClearanceWatch,
                              assumable_joints, silent_standing)
from .world.stand_ins import unknown_robots
from .world.kinematics import Kinematics
from .plugin_api.plugin import HuskyPlugin, UnknownPluginError, load_plugins
from .robot_interface.robot import HOLD_ANSWER_DEADLINE, HuskyRobotInterface
from .robot_interface.connections import RosConnections
from .robot_interface.mocap import subscribe_mocap
from .robot_interface.mocap_relay import MocapRelayInterface
from .robot_interface.mocap_state import pose_lost
from .robot_interface.soft_stop import STOP_ALL_REASON, MotionRefused
from scaffolding_assembly_core.ids import robot_id, tracked_id
from scaffolding_assembly_core.scene import Scene
from .world.scene import PluginScene, take_snapshot, tracked_body
from .ui.layout import default_layout_path, read_layout
from .ui.remote import RemoteGui, RemoteServer
from .ui.visualization import Visualization
from .world.measured import TrackedObject, WorldState

#: Most ROS callbacks run in one tick; the rest wait, so a flood cannot starve the plugins.
ROS_CALLBACKS_PER_TICK = 5000
#: Seconds a startup step must take to be named in the startup line.
STARTUP_SLOW_STEP = 0.2


@dataclass
class _LoadedPlugin:
    """One plugin and everything the monitor tracks about it.

    Attributes:
        plugin: The plugin instance.
        ctx: Its context, kept here rather than on the plugin; plugins get it as a hook argument.
        stopped: Set once it or a dependency failed too often; no longer stepped or drawn, but loaded.
        set_up: Whether its setup was started; teardown runs only if so.
        closed: Whether its teardown has run.
        errors: Consecutive ticks in which it raised.
        last_error_tick: Index of the tick it last raised in.
    """

    plugin: HuskyPlugin
    ctx: PluginContext
    stopped: bool = False
    set_up: bool = False
    closed: bool = False
    errors: int = 0
    last_error_tick: int = -1

    @property
    def name(self) -> str:
        """str: The plugin's unique name."""
        return self.plugin.name


def _prefixed(message: str, source: str) -> str:
    """The line for stdout and the ROS log: "[source] message", or the message alone from the monitor itself."""
    return message if source == RUNTIME else f"[{source}] {message}"


class HuskyMonitor(Node):
    """The monitor node. Plugins reach it only through their PluginContext.

    Threads:
      1. Main: one asyncio loop runs the tick, ROS callbacks, plugin hooks and tasks; all state lives here, unlocked.
      2. viser's: GUI callbacks may only call PluginContext.submit (via defer) and return.
      3. Workers (run_in_thread, planner executors): compute on copies such as the snapshot, never shared state.

    - ! ROS callbacks run only at the start of each tick, so a topic faster than queue depth x tick rate
      loses messages: give one whose every sample matters a deeper queue.
    - ! Construct it inside a running asyncio loop: plugin setup may start tasks.
    """

    def __init__(self):
        """Bring up state, scene, UI and plugins. `run` then starts ticking."""
        super().__init__("husky_monitor")
        #: The newest log lines, for the console plugin. The monitor logs through `_ros_logger`; what the robot
        #: interfaces log through `get_logger` is kept too, as "robots".
        self.console_log = ConsoleLog()
        self._ros_logger = super().get_logger()
        self._robots_logger = ConsoleLogger(self._ros_logger.name, ROBOTS, self.console_log)
        # When startup began, and how long each timed step took; logged as one line after the first tick.
        self._startup_started = time.perf_counter()
        self._startup_times: dict[str, float] = {}

        self._config = config_from_ros_parameters(self)
        self._world = WorldState(mocap_relay=MocapRelayInterface(self, self.now))
        self._loaded: dict[str, _LoadedPlugin] = {}
        # The mocap subscription of each tracked object, by object name.
        self._object_connections: dict[str, RosConnections] = {}

        # Monotonic tick counter.
        self._tick_index = 0

        # ? Used only to run ready callbacks when the tick says; see _pump_ros.
        self._executor = SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self)

        self._kinematics: Kinematics | None = None
        #: The live scene plugins edit, and this tick's copy of it (`take_snapshot`).
        self._scene = Scene()
        self._snapshot = Scene()
        #: Checks the plugins' clearances (`ctx.clearance`) on its own worker.
        self._clearances = ClearanceChecker()
        #: The (context, clearance or watch, serial) of each robot the running clearance check looks at, and when the
        #: watches last joined one.
        self._clearances_asked: list[tuple] = []
        self._watched_at = -math.inf
        #: The last TRIPS_KEPT clearance trips of every plugin, oldest first; replaced on each trip.
        self.clearance_trips: tuple[ClearanceTrip, ...] = ()
        self._viz: Visualization | None = None
        #: The remote panel, only when started with `remote_port` (`ui/remote.py`).
        self._remote: RemoteServer | None = None
        # * Built before the plugins, so tasks started in their setup are timed too.
        self._timer = TickTimer(asyncio.get_running_loop(),
                                late_after=self._config.tick_period * self._config.late_tick_warn_ratio,
                                repeat_after=self._config.late_tick_warn_period,
                                log_warn=lambda message: self.log_warn(message, TICKS),
                                on_tick=lambda late: self.console_log.count_tick(late, self._config.tick_period))
        # Why each stopped plugin stopped, by name, for the banner.
        self._stop_reasons: dict[str, str] = {}
        # Topics whose messages did not decode, so each is reported once.
        self._undecodable: set[str] = set()
        self._shut_down = False

        try:
            self._build()
        except Exception:
            # Release what was already acquired, e.g. the viser server.
            self._release()
            raise

    def _build(self) -> None:
        """Construct the kinematics, the UI and the plugins. Called once, by __init__."""
        with self._timed("kinematics"):
            self._kinematics = Kinematics(self._config.robots, log_warn=self.log_warn)
        with self._timed("viser servers"):
            layout = read_layout(self._config.layout or default_layout_path(), self.log_warn)
            if layout.source is not None:
                self.log_info(f"layout from {layout.source}")
            if layout.preferences.ghost_timeout is not None:
                self._config = replace(self._config, ghost_timeout=layout.preferences.ghost_timeout)
            self._viz = Visualization(port=self._config.viser_port, phone_port=self._config.phone_port,
                                      layout=layout)
        port, phone_port = self._viz.ports
        self.log_info(f"UI at http://localhost:{port}, phone page at http://<this PC's IP>:{phone_port}")

        for robot_config in self._config.robots:
            with self._timed(f"robot {robot_config.serial} interface"):
                self._world.add_robot(HuskyRobotInterface(self, robot_config))
            with self._timed(f"robot {robot_config.serial} model in viser"):
                self._viz.load_robot(robot_config)

        # Create plugins in dependency order
        with self._timed("plugin import and construction"):
            plugins = load_plugins(self._config.enabled_plugins, self.log_error)
        experimental = [plugin.name for plugin in plugins if plugin.experimental]
        if experimental:
            self.log_warn(f"experimental plugins, their behaviour and API may change: {', '.join(experimental)}")
        for plugin in plugins:
            ctx = PluginContext(
                name=plugin.name,
                monitor=self,
                view=self._viz.view_for(plugin.name, plugin.hidden, plugin.tab_path, plugin.icon),
                scene=PluginScene(self._scene, plugin.name,
                                  log_warn=lambda message, name=plugin.name: self.log_warn(message, name),
                                  snapshot=lambda: self._snapshot),
                kinematics=self._kinematics,
                dependencies=plugin.requires + plugin.uses,
            )
            self._loaded[plugin.name] = _LoadedPlugin(plugin=plugin, ctx=ctx)

        # A plugin failing setup is stopped with its dependents; those are never set up.
        for loaded in self._loaded.values():
            if loaded.stopped:
                continue
            loaded.set_up = True
            try:
                with self._timed(f"plugin {loaded.name!r} setup"):
                    loaded.plugin.setup(loaded.ctx)
            except Exception:
                self.log_error(f"plugin {loaded.name!r} failed in setup:\n{traceback.format_exc()}")
                self._stop(loaded, "failed in setup")
        for label in self._viz.place_plugin_windows():
            self.log_warn(f"layout: no plugin made a window {label!r}; its entry in panels is skipped")
        if self._config.remote_port > 0:
            self._start_remote(self._config.remote_port)

    def _start_remote(self, port: int) -> None:
        """Serve the remote panel on `port` of this PC; it presses and sets only while everything is simulated.

        Raises:
            RuntimeError: The port is taken.
        """
        remote = RemoteGui(self._viz.server, self._world.simulation_problem)
        try:
            self._remote = RemoteServer(remote, port, self.log_info)
        except OSError as error:
            raise RuntimeError(f"Port {port} is taken ({error}): is another monitor running? Stop it, or pick another "
                               f"port with remote_port:=<port>.") from error
        self.log_warn(f"REMOTE PANEL ON at http://127.0.0.1:{port}: a script on this PC can press every button; "
                      f"it is refused unless every robot, tool and the mocap relay is simulated (remote_port)")

    @contextmanager
    def _timed(self, what: str):
        """Record how long the body took, for `_log_startup`."""
        started = time.perf_counter()
        try:
            yield
        finally:
            self._startup_times[what] = time.perf_counter() - started

    def _log_startup(self) -> None:
        """Log how long startup took, naming the steps slower than STARTUP_SLOW_STEP."""
        slow = sorted(((seconds, what) for what, seconds in self._startup_times.items()
                       if seconds >= STARTUP_SLOW_STEP), reverse=True)
        steps = "; slowest: " + ", ".join(f"{what} {seconds * 1e3:.0f} ms" for seconds, what in slow) if slow else ""
        self.log_info(f"started in {(time.perf_counter() - self._startup_started) * 1e3:.0f} ms{steps}")

    # --- --- --- --- --- FOR PluginContext (documented there) --- --- --- --- ---

    @property
    def config(self) -> MonitorConfig:
        """MonitorConfig: Read-only run configuration."""
        return self._config

    @property
    def timer(self) -> TickTimer:
        """TickTimer: Times each tick's parts and every plugin task's steps."""
        return self._timer

    @property
    def world(self) -> WorldState:
        """WorldState: Measured reality."""
        return self._world

    def now(self) -> float:
        """Current ROS time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def clearance_tripped(self, trip: ClearanceTrip) -> None:
        """Keep a clearance trip, for `PluginContext.clearance_trips`."""
        self.clearance_trips = (*self.clearance_trips, trip)[-TRIPS_KEPT:]

    def get_logger(self) -> RcutilsLogger:
        """The node's logger; what is logged through it also goes in `console_log`, as "robots".

        ? rclpy calls it while the node is built, before `console_log` exists: those lines go to the ROS log only.
        """
        return getattr(self, "_robots_logger", None) or super().get_logger()

    def log_info(self, message: str, source: str = RUNTIME) -> None:
        """Log `message` at info level, from `source`: a plugin's name, or a source in `console_log`."""
        # ! One rclpy call per level: rclpy refuses a call site that logs at more than one level.
        if self._ros_logger.info(_prefixed(message, source)):
            self.console_log.add(LoggingSeverity.INFO, source, message)

    def log_warn(self, message: str, source: str = RUNTIME) -> None:
        """Log `message` at warning level, from `source`."""
        if self._ros_logger.warning(_prefixed(message, source)):
            self.console_log.add(LoggingSeverity.WARN, source, message)

    def log_error(self, message: str, source: str = RUNTIME) -> None:
        """Log `message` at error level, from `source`."""
        if self._ros_logger.error(_prefixed(message, source)):
            self.console_log.add(LoggingSeverity.ERROR, source, message)

    def plugin(self, name: str) -> HuskyPlugin:
        """Look up a loaded plugin by name; KeyError if none is loaded."""
        try:
            return self._loaded[name].plugin
        except KeyError:
            raise KeyError(f"plugin {name!r} is not loaded") from None

    def track_object(self, name: str, mocap_id: int, geometry: Geometry | None = None,
                     touches: tuple[str, ...] = (), label: str = "") -> TrackedObject:
        """Register a tracked object, describe it in the scene, and subscribe to its mocap pose."""
        if name in self._world.tracked_objects:
            raise ValueError(f"object {name!r} is already tracked")
        obj = TrackedObject(name=name, mocap_id=mocap_id)
        connections = RosConnections(self)
        # * Stored exactly like a robot base's pose.
        subscribe_mocap(connections, mocap_id, obj, self.now)
        if geometry is not None and not geometry.collision:
            self.log_warn(f"tracked object {name!r} has no collision meshes: it is drawn but never collides")
        self._world.tracked_objects[name] = obj
        self._scene.put(tracked_body(name, geometry, touches, label))
        self._object_connections[name] = connections
        return obj

    def untrack_object(self, name: str) -> None:
        """Unsubscribe a tracked object and remove it from the registry."""
        connections = self._object_connections.pop(name, None)
        if connections is not None:
            connections.destroy_all()
        self._world.tracked_objects.pop(name, None)
        self._scene.remove(tracked_id(name))

    # --- --- --- --- --- RUN --- --- --- --- ---

    async def run(self) -> None:
        """Tick every `tick_period` until Ctrl-C or SIGTERM.

        ! A tick that runs late is not made up with a burst of fast ones: the schedule restarts from it.
        """
        loop = asyncio.get_running_loop()
        stop = asyncio.Event()
        signals = (signal.SIGINT, signal.SIGTERM)
        for number in signals:
            loop.add_signal_handler(number, stop.set)

        # * Everything alive now (modules, models, the viser scene) lives until shutdown: keep it out of later
        #   garbage collections, which hold the GIL on whichever thread runs them.
        gc.freeze()
        try:
            due = loop.time()
            while not stop.is_set():
                started = loop.time()
                self._timer.start_tick(self._tick_index + 1, late=started - due)
                if self._tick_index == 0:
                    with self._timed("first tick"):
                        await self._tick()
                    self._log_startup()
                else:
                    await self._tick()
                due = max(due, started) + self._config.tick_period
                await asyncio.sleep(max(due - loop.time(), 0.0))
        finally:
            # * A second Ctrl-C during shutdown now interrupts it.
            for number in signals:
                loop.remove_signal_handler(number)
            self.log_info("stopping: cancelling plugin tasks and tearing down")

    # --- --- --- --- --- TICK --- --- --- --- ---

    async def _tick(self) -> None:
        """One tick. The order below is deliberate; see the comment on each step."""
        self._tick_index += 1

        # 1. Run every ROS callback that is waiting, so the world is as fresh as it gets. Message signals record
        #    here, inside the callbacks.
        with self._timer.part("ROS callbacks"):
            count = self._pump_ros()
        self._timer.note("ROS callbacks", f"{count} callbacks")

        # 2. Soft stop before any plugin can command new actions: from here on, the robots refuse them.
        if self._viz.take_stop_request():
            self._soft_stop()

        # 3. Fix forward kinematics for this tick, before anything reads a link pose.
        with self._timer.part("kinematics"):
            self._kinematics.update(self._world)

        # 4. Copy the whole world before any plugin runs, for planners and the 3D view.
        now = self.now()
        with self._timer.part("scene snapshot"):
            snapshot = self._snapshot = take_snapshot(self._scene, self._world, self._kinematics,
                                                      self._tick_index, now)

        # 5. Step each plugin, in dependency order: intents, then update. Each hook is timed for stall reports.
        for loaded in self._loaded.values():
            if not loaded.stopped:
                with self._timer.part(f"plugin {loaded.name!r} update"):
                    self._step_plugin(loaded)

        # 6. Stop robots too close to something (`ctx.clearance`) and cancel the tasks whose freeze broke, then
        #    resume tasks waiting for this tick, in dependency order; yielding once lets each step before the draw.
        #    ? Stopped plugins too: their cancelled tasks may still be cleaning up.
        try:
            self._check_clearances(snapshot, now)
        except Exception:
            self.log_error(f"clearance check failed:\n{traceback.format_exc()}")
        for loaded in self._loaded.values():
            if not loaded.stopped:
                try:
                    loaded.ctx._check_freezes()
                except Exception:
                    self._plugin_failed(loaded, "freezes")
            loaded.ctx._wake_tick_waiters()
        await asyncio.sleep(0)

        # 7. Sample tick signals last, so they see this tick's measurements, link poses and commands alike.
        for loaded in self._loaded.values():
            if not loaded.stopped:
                try:
                    loaded.ctx._sample_traces(now)
                except Exception:
                    self._plugin_failed(loaded, "traces")

        # 8. Draw. While paused (for text selection), only robots and the scene are drawn, not plugins.
        with self._viz.atomic():
            with self._timer.part("robots and scene draw"):
                self._viz.draw(snapshot)
            for loaded in self._loaded.values() if not self._viz.paused else ():
                if loaded.stopped:
                    continue
                try:
                    with self._timer.part(f"plugin {loaded.name!r} draw"):
                        loaded.plugin.draw(loaded.ctx)
                except Exception:
                    self._plugin_failed(loaded, "draw")

    def _pump_ros(self) -> int:
        """Run every ROS callback that is ready: subscriptions, service answers, timers.

        A callback that raises is logged and dropped.

        Returns:
            int: How many callbacks ran.
        """
        count = self._drain_subscriptions()
        for _ in range(max(ROS_CALLBACKS_PER_TICK - count, 0)):
            try:
                handler, _entity, _node = self._executor.wait_for_ready_callbacks(timeout_sec=0.0)
            except TimeoutException:
                return count  # nothing more is ready
            count += 1
            handler()
            if handler.exception() is not None:
                self.log_error(f"ROS callback failed:\n{handler.exception()!r}")
        self.log_warn(f"more than {ROS_CALLBACKS_PER_TICK} ROS callbacks were ready in one tick; "
                      f"the rest run next tick")
        return count

    def _drain_subscriptions(self) -> int:
        """Take every queued message of every subscription, oldest first, and run the callbacks.

        A newest-only subscription (`RosConnections.subscription`) hands each message to its `on_stamp`, then decodes
        and calls back the newest message only, unless its `decode_every` says every message is wanted.
        ! The executor takes only one message per subscription per tick: a 100 Hz topic would be read at
          the tick rate, from the old end of its queue (measured: about 1 s behind with depth 100).

        Returns:
            int: How many messages were taken, at most ROS_CALLBACKS_PER_TICK.
        """
        taken = 0
        for subscription in self.subscriptions:
            messages = []
            while taken < ROS_CALLBACKS_PER_TICK:
                try:
                    with subscription.handle:
                        message_and_info = subscription.handle.take_message(subscription.msg_type, subscription.raw)
                except _rclpy.RCLError as error:
                    # * A message that does not decode (usually a publisher built with another message definition)
                    #   is skipped, not fatal; warned once per topic.
                    if subscription.topic_name not in self._undecodable:
                        self._undecodable.add(subscription.topic_name)
                        self.log_error(f"cannot decode messages on {subscription.topic_name}: is the publisher "
                                       f"built with the same message definition? Skipping them.\n{error}")
                    break
                if message_and_info is None:
                    break  # this queue is empty
                taken += 1
                messages.append(message_and_info[0])
            decode_every = getattr(subscription, "decode_every", None)
            callback = subscription.callback
            if messages and decode_every is not None:
                if subscription.on_stamp is not None:
                    for data in messages:
                        subscription.on_stamp(data)
                if not decode_every():
                    messages = messages[-1:]
                callback = subscription.decode
            for message in messages:
                try:
                    callback(message)
                except Exception as error:
                    self.log_error(f"ROS callback of {subscription.topic_name} failed:\n{error!r}")
        return taken

    def _soft_stop(self) -> None:
        """Stop every robot, and cancel every plugin task but those spawned with `survives_soft_stop`.

        - In the runtime so it works whichever plugins are loaded.
        - Each robot refuses motion commands until Resume, so queued intents still run: a Start clicked just before
          Stop gets RobotStopped, a Load just loads.
        - ! A robot that raises is logged; the other robots are still stopped, and the tick goes on.
        """
        self.log_warn("SOFT STOP: stopping every robot and cancelling the plugin tasks that may move one")
        for serial, robot in self._world.robots.items():
            try:
                robot.soft_stop(STOP_ALL_REASON)
            except Exception:
                self.log_error(f"SOFT STOP: stopping {serial} failed:\n{traceback.format_exc()}")
        for loaded in self._loaded.values():
            cancelled = loaded.ctx._cancel_for_soft_stop()
            if cancelled:
                self.log_warn(f"SOFT STOP: cancelled {', '.join(repr(name) for name in cancelled)}")

    def _check_clearances(self, snapshot: Scene, now: float) -> None:
        """Trip what the last clearance check found too close, fill in the watches, then check this tick's snapshot.

        A robot whose base pose is lost trips at once; the rest is checked on the worker, a tick or two behind.
        Watches (`ClearanceWatch`) join a check every WATCH_EVERY; they only report.
        """
        found = self._clearances.finished()
        if found is not None:
            # * Watches take their answer whole: a robot too close (with a hit), or one it cannot check.
            for _ctx, watch, _serial in self._clearances_asked:
                if isinstance(watch, ClearanceWatch):
                    watch.found, watch.unchecked, watch.checked_at = {}, {}, now
            for (ctx, clearance, serial), why, hit in found:
                if isinstance(clearance, ClearanceWatch):
                    (clearance.found if hit is not None else clearance.unchecked)[serial] = why
                else:
                    ctx._trip_clearance(clearance, serial, why, hit)
            # * What the check found nothing for is clear: a `refuse_first` clearance may now be driven under.
            tripped = {key for key, _why, _hit in found}
            for key in self._clearances_asked:
                if key not in tripped and isinstance(key[1], Clearance):
                    key[1].checked = True
        asked, standing = [], silent_standing(self._world, now)
        for loaded in self._loaded.values():
            if loaded.stopped:
                continue
            for clearance in list(loaded.ctx._clearances):
                for serial in clearance.serials:
                    base = self._world.robots[serial].base
                    if lost := pose_lost(base.mocap_id, base.state, now):
                        loaded.ctx._trip_clearance(clearance, serial, f"cannot be checked: {lost}")
                        break
                    robot = snapshot.robots.get(robot_id(serial))
                    assumable = (assumable_joints(robot.model.movable_joints, clearance.unknown_arms)
                                 if robot is not None else frozenset())
                    asked.append(((loaded.ctx, clearance, serial), robot_id(serial), clearance.margin, assumable,
                                  clearance.unknown_robots | standing, clearance.check_self,
                                  clearance.pair_margins))
        watching = now - self._watched_at >= WATCH_EVERY
        for loaded in self._loaded.values() if watching else ():
            if loaded.stopped:
                continue
            for watch in loaded.ctx._watches:
                for serial in watch.serials:
                    own = robot_id(serial)
                    robot = snapshot.robots.get(own)
                    if robot is not None:
                        asked.append(((loaded.ctx, watch, serial), own, watch.margin,
                                      assumable_joints(robot.model.movable_joints, watch.unknown_arms),
                                      unknown_robots(snapshot, {own}), watch.check_self, watch.pair_margins))
        if asked and self._clearances.check(snapshot, asked):
            self._clearances_asked = [key for key, *_rest in asked]
            if watching:
                self._watched_at = now

    def _step_plugin(self, loaded: _LoadedPlugin) -> None:
        """Give one plugin its turn: count failed tasks and message signals, run intents, then update.

        Each part is caught on its own, so one failing still lets the others run unless the plugin got stopped.
        """
        if loaded.ctx._take_task_failures():
            self._plugin_failed(loaded, "a task", details="")
        if (skipped := loaded.ctx._take_signal_failures()) is not None:
            self._plugin_failed(loaded, "a message signal", details=skipped)
        # Intents first, so UI work is applied before the update that reacts to it.
        if not loaded.stopped:
            try:
                loaded.ctx._drain_intents()
            except Exception:
                self._plugin_failed(loaded, "intents")
        if not loaded.stopped:
            try:
                loaded.plugin.update(loaded.ctx)
            except MotionRefused as refused:
                # ! No failure, but the rest of this update was skipped: check `soft_stopped` and the lease first.
                self.log_warn(f"plugin {loaded.name!r} update ended: {refused}")
            except Exception:
                self._plugin_failed(loaded, "update")

    # --- --- --- --- --- ERRORS --- --- --- --- ---

    def _plugin_failed(self, loaded: _LoadedPlugin, hook: str, details: str | None = None) -> None:
        """Log that a plugin raised in `hook`, and stop it if it keeps doing so.

        Args:
            loaded: The plugin whose work raised.
            hook: Which part was running, for the log message.
            details: Extra log text; None logs the exception being handled, "" nothing.
        """
        if details is None:
            details = traceback.format_exc()
        self.log_error(f"plugin {loaded.name!r} failed in {hook}" + (f":\n{details}" if details else ""))
        if loaded.last_error_tick == self._tick_index:
            return  # already counted this tick
        # Consecutive only if it also failed in the tick immediately before.
        consecutive = loaded.last_error_tick == self._tick_index - 1
        loaded.errors = loaded.errors + 1 if consecutive else 1
        loaded.last_error_tick = self._tick_index

        if loaded.errors >= self._config.max_plugin_errors:
            self._stop(loaded, f"failed in {hook}, {loaded.errors} ticks in a row")

    def _stop(self, loaded: _LoadedPlugin, reason: str) -> None:
        """Stop a failing plugin and every plugin that depends on it, and show the monitor as broken.

        Only their tasks are cancelled; their UI stays until shutdown. There is no recovery short of a restart.

        Args:
            loaded: The plugin that failed.
            reason: Why, for the banner and the log.
        """
        to_stop = {loaded.name: reason}
        # Plugins are in dependency order, so one pass also catches dependents of dependents.
        for other in self._loaded.values():
            if other.stopped or other.name in to_stop:
                continue
            broken = [name for name in other.plugin.requires if name in to_stop]
            if broken:
                to_stop[other.name] = f"stopped because it depends on {broken[0]!r}"

        for name, why in to_stop.items():
            stopping = self._loaded[name]
            stopping.stopped = True
            stopping.ctx._close()
            self._stop_reasons[name] = why
            self.log_error(f"STOPPED plugin {name!r}: {why}. The monitor is broken; restart it.")
        self._viz.show_broken(self._stop_reasons)

    # --- --- --- --- --- SHUTDOWN --- --- --- --- ---

    async def shutdown(self) -> None:
        """Cancel every plugin's tasks, let them clean up, then tear everything down.

        Reverse dependency order, so cleanup can still use dependencies; ROS keeps running so a final hold
        takes effect. Safe to call twice.
        """
        if self._shut_down:
            return
        self._shut_down = True

        keep_alive = asyncio.get_running_loop().create_task(self._keep_alive(), name="shutdown ticks")
        try:
            for loaded in reversed(self._loaded.values()):
                tasks = loaded.ctx._close()
                if tasks:
                    _done, pending = await asyncio.wait(tasks, timeout=self._config.shutdown_grace)
                    if pending:
                        self.log_warn(f"plugin {loaded.name!r} has {len(pending)} task(s) still "
                                      f"cleaning up after {self._config.shutdown_grace} s; "
                                      f"tearing down without them")
                self._close(loaded)
            # * A hold just asked of an arm relay gets its answer, or its deadline, while ROS still runs.
            robots = self._world.robots.values()
            give_up = time.monotonic() + 2 * HOLD_ANSWER_DEADLINE
            while any(robot.hold_pending for robot in robots) and time.monotonic() < give_up:
                await asyncio.sleep(self._config.tick_period)
        finally:
            keep_alive.cancel()
            # ! After this nothing answers: a hold still pending goes to each arm now.
            for robot in self._world.robots.values():
                robot.settle_hold("the monitor shuts down")
            self._release()

    async def _keep_alive(self) -> None:
        """A reduced tick during shutdown: ROS, kinematics, the world copy and tick waiters, no hooks."""
        while True:
            self._pump_ros()
            self._tick_index += 1
            self._kinematics.update(self._world)
            self._snapshot = take_snapshot(self._scene, self._world, self._kinematics, self._tick_index, self.now())
            for loaded in self._loaded.values():
                loaded.ctx._wake_tick_waiters()
            await asyncio.sleep(self._config.tick_period)

    def _close(self, loaded: _LoadedPlugin) -> None:
        """Run a plugin's teardown hook, if it was set up, and take its UI away. Once."""
        if loaded.closed:
            return
        loaded.closed = True
        if loaded.set_up:
            try:
                loaded.plugin.teardown(loaded.ctx)
            except Exception:
                self.log_error(f"plugin {loaded.name!r} failed in teardown:\n"
                               f"{traceback.format_exc()}")
        loaded.ctx.view.clear()
        # * Its bodies go with it, so they stop being obstacles for everyone else.
        self._scene.remove_prefix(f"{loaded.name}/")

    def _release(self) -> None:
        """Release plugins, UI and the executor, in reverse build order.

        ! Must run on Ctrl-C: viser's server thread outlives rclpy.shutdown(). Safe after a partial construction.
        """
        for loaded in reversed(self._loaded.values()):
            loaded.ctx._close()
            self._close(loaded)
        if self._remote is not None:
            self._remote.stop()
        if self._viz is not None:
            self._viz.stop()
        self._clearances.close()
        self._executor.shutdown()
        self._timer.stop()


# --- --- --- --- --- MAIN --- --- --- --- ---

#: Seconds a busy thread may keep the GIL while another waits for it (Python's default is 5 ms).
#: ? Each time the main thread gives up the GIL (a ROS wait, a socket write), it can wait this long to get it
#:   back while a worker (planning, loading) runs Python: at 5 ms a 0.1 ms tick took ~390 ms, at 1 ms ~70 ms.
GIL_SWITCH_INTERVAL = 0.001


async def _run_monitor() -> None:
    """Build the monitor, tick until stopped, then shut it down cleanly."""
    monitor = HuskyMonitor()
    try:
        await monitor.run()
    finally:
        await monitor.shutdown()
        monitor.destroy_node()


def main(args: list[str] | None = None) -> None:
    """Run the monitor until interrupted, reading sys.argv when `args` is None. Configured by ROS parameters."""
    # ! No rclpy signal handler: it would shut ROS down before plugin tasks send their final commands.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    sys.setswitchinterval(GIL_SWITCH_INTERVAL)
    try:
        asyncio.run(_run_monitor())
    except (ConfigError, UnknownPluginError) as error:
        # * A config mistake: the message says what to fix, and a traceback would only bury it.
        print(f"\n{error}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        pass  # Ctrl-C during startup, or a second one during shutdown
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
