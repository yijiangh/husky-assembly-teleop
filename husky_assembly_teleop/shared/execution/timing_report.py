"""What a timed path asks of the arms, sample by sample: speed, the limit that holds it back, rests, the grasp.

The grasp is for two arms holding one bar: how far their tool0 frames drift from where they held it at the start.
Read from the samples themselves (`Retimed`, or a recorded command), so it reports what was or would be sent.
Pure: no ROS; `draw` uses matplotlib's `Figure` with Agg, never pyplot, so any thread may call it.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from scipy.spatial.transform import Rotation

from scaffolding_assembly_core.geometry import Pose, compose, invert
from scaffolding_assembly_core.kinematics import link_poses
from scaffolding_assembly_core.robot import FLANGE_SUFFIX

from ...robot_interface.arm import JOINT_MOVE_MAX_SPEED, JOINT_PATH_MAX_ACCELERATION
from .retime import cubic_accelerations

#: A limit counts as holding the motion back where it is used to at least this share.
BINDING = 0.9
#: Below this speed, rad/s on every joint, a sample counts as at rest.
AT_REST = 1e-6
#: Points per sample interval the grasp is measured at on the controller's cubic, inside the interval.
GRASP_POINTS = 3
#: The two arms that hold a bar together.
LEFT, RIGHT = "left_ur_arm", "right_ur_arm"


@dataclass(frozen=True)
class TimingProfile:
    """A timed path, sample by sample.

    Attributes:
        times: Seconds of each sample (M,).
        speed: The fastest joint's speed at each sample, rad/s (M,); `speed_joint` names its column.
        acceleration: The largest acceleration of the controller's cubic in each interval, rad/s^2 (M - 1,);
            `acceleration_joint` names its column.
        limit: What holds each interval back: "speed", "acceleration", or "" for neither (a slower time asked, or a
            gentler profile than the limits allow).
        rests: The samples where the arms come to rest inside the path, one per rest however long it lasts.
        grasp_mm, grasp_deg: For two arms holding one bar, how far right tool0 seen from left tool0 is from where it
            was at the first sample, at each sample and on the cubic between (M + (M - 1) * GRASP_POINTS,); else None.
        names: The columns' joint names.
        max_speed, max_acceleration: The limits the path was judged against, rad/s and rad/s^2.
    """

    times: np.ndarray
    speed: np.ndarray
    speed_joint: np.ndarray
    acceleration: np.ndarray
    acceleration_joint: np.ndarray
    limit: tuple[str, ...]
    rests: tuple[int, ...]
    grasp_mm: np.ndarray | None
    grasp_deg: np.ndarray | None
    names: tuple[str, ...]
    max_speed: float
    max_acceleration: float


def profile(positions: np.ndarray, velocities: np.ndarray, duration: float, names: Sequence[str],
            held_urdf: Path | None = None, *, max_speed: float = JOINT_MOVE_MAX_SPEED,
            max_acceleration: float = JOINT_PATH_MAX_ACCELERATION) -> TimingProfile:
    """Profile a timed path.

    Args:
        positions: Samples (M x D), radians, evenly spread over `duration`.
        velocities: Their velocities (M x D), rad/s.
        duration: Seconds from the first sample to the last.
        names: The columns' joint names.
        held_urdf: The robot's URDF when its two arms hold one bar, to measure the grasp; else None.
        max_speed: The speed limit the timing kept, rad/s.
        max_acceleration: The acceleration limit the timing kept, rad/s^2 (`Retimed.acceleration`).

    Returns:
        TimingProfile: The profile.
    """
    positions, velocities = np.asarray(positions, dtype=float), np.asarray(velocities, dtype=float)
    step = duration / (len(positions) - 1)
    speeds = np.abs(velocities)
    acceleration = cubic_accelerations(positions, velocities, step)
    speed_share = np.maximum(speeds[:-1].max(axis=1), speeds[1:].max(axis=1)) / max_speed
    acceleration_share = acceleration.max(axis=1) / max_acceleration
    limit = tuple("speed" if s >= BINDING and s >= a else "acceleration" if a >= BINDING else ""
                  for s, a in zip(speed_share, acceleration_share))
    still = speeds[1:-1].max(axis=1) < AT_REST
    rests = tuple(int(k) + 1 for k in np.flatnonzero(still & ~np.concatenate([[False], still[:-1]])))
    grasp_mm = grasp_deg = None
    if held_urdf is not None:
        grasp_mm, grasp_deg = grasp_error(held_urdf, names, with_cubic(positions, velocities, step))
    return TimingProfile(np.linspace(0.0, duration, len(positions)), speeds.max(axis=1), speeds.argmax(axis=1),
                         acceleration.max(axis=1), acceleration.argmax(axis=1), limit, rests, grasp_mm, grasp_deg,
                         tuple(names), max_speed, max_acceleration)


def grasp_error(urdf: Path, names: Sequence[str], rows: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """How far right tool0, seen from left tool0, is from where it is at the first row: millimetres and degrees.

    Args:
        urdf: The robot's URDF.
        names: The rows' joint names, both arms'.
        rows: Joint values (K x D), radians.

    Returns:
        tuple[np.ndarray, np.ndarray]: Distance (K,), mm, and turn (K,), degrees.
    """
    links = (f"{LEFT}{FLANGE_SUFFIX}", f"{RIGHT}{FLANGE_SUFFIX}")
    first = None
    distance, turn = np.zeros(len(rows)), np.zeros(len(rows))
    for k, row in enumerate(rows):
        # * The root at the origin: the grasp is the same wherever the robot stands.
        poses = link_poses(urdf, Pose(), dict(zip(names, row)), links)
        grasp = compose(invert(poses[links[0]]), poses[links[1]])
        if first is None:
            first = invert(grasp)
        off = compose(first, grasp)
        distance[k] = 1e3 * float(np.linalg.norm(off.position))
        turn[k] = float(np.degrees(Rotation.from_quat(off.orientation).magnitude()))
    return distance, turn


def with_cubic(positions: np.ndarray, velocities: np.ndarray, step: float) -> np.ndarray:
    """The samples with GRASP_POINTS points of the controller's cubic between each two, in time order."""
    t = np.linspace(0.0, 1.0, GRASP_POINTS + 2)[1:-1, None, None]
    p0, p1, v0, v1 = positions[:-1], positions[1:], velocities[:-1], velocities[1:]
    inside = (p0 * (2 * t ** 3 - 3 * t ** 2 + 1) + step * v0 * (t ** 3 - 2 * t ** 2 + t)
              + p1 * (3 * t ** 2 - 2 * t ** 3) + step * v1 * (t ** 3 - t ** 2))
    rows = np.concatenate([positions[:-1, None], np.swapaxes(inside, 0, 1)], axis=1).reshape(-1, positions.shape[1])
    return np.vstack([rows, positions[-1:]])


def summary(timing: TimingProfile) -> list[str]:
    """A few lines on a profile: duration, top speed, what limits where, rests, the grasp.

    Args:
        timing: The profile.

    Returns:
        list[str]: The lines.
    """
    seconds = float(timing.times[-1])
    step = seconds / (len(timing.times) - 1)
    shares = {name: sum(label == name for label in timing.limit) * step for name in ("speed", "acceleration", "")}
    fastest = _joint(timing.names, timing.speed_joint[timing.speed.argmax()])
    hardest = _joint(timing.names, timing.acceleration_joint[timing.acceleration.argmax()])
    lines = [f"{seconds:.2f} s in {len(timing.times)} samples ({step:.2f} s apart); fastest joint "
             f"{np.degrees(timing.speed.max()):.1f}°/s ({fastest}), cubic up to "
             f"{np.degrees(timing.acceleration.max()):.0f}°/s² ({hardest})",
             f"held back by the speed limit ({np.degrees(timing.max_speed):.0f}°/s) {shares['speed']:.1f} s, by the "
             f"acceleration limit ({np.degrees(timing.max_acceleration):.0f}°/s²) {shares['acceleration']:.1f} s, "
             f"by neither {shares['']:.1f} s",
             f"rests inside the path: {len(timing.rests)}"
             + (f" (at {', '.join(f'{timing.times[k]:.1f}' for k in timing.rests[:12])} s"
                f"{', ...' if len(timing.rests) > 12 else ''})" if timing.rests else "")]
    if timing.grasp_mm is not None:
        lines.append(f"grasp off its start by up to {timing.grasp_mm.max():.2f} mm and {timing.grasp_deg.max():.3f}°")
    return lines


def draw(timings: Sequence[tuple[str, TimingProfile]], title: str, out: Path) -> None:
    """Draw one or more profiles, one column each: speed with what limits it, acceleration, and the grasp; save a PNG.

    Args:
        timings: (label, profile) per column, e.g. the recorded command and the path timed now.
        title: The figure's title.
        out: Where to save it.
    """
    rows = 3 if any(timing.grasp_mm is not None for _label, timing in timings) else 2
    figure = Figure(figsize=(6.5 * len(timings), 2.6 * rows), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(rows, len(timings), squeeze=False, sharex="col")
    colors = {"speed": "tab:blue", "acceleration": "tab:orange", "": "0.6"}
    for column, (label, timing) in enumerate(timings):
        t = timing.times
        speed, acceleration = axes[0][column], axes[1][column]
        middle = (t[:-1] + t[1:]) / 2.0
        for name, color in colors.items():
            mask = np.array([limit == name for limit in timing.limit])
            speed.scatter(middle[mask], np.degrees(np.maximum(timing.speed[:-1], timing.speed[1:])[mask]), s=4,
                          color=color, label=f"held back by {name or 'neither'}")
        speed.plot(t, np.degrees(timing.speed), color="0.3", linewidth=0.6)
        for rest in timing.rests:
            speed.axvline(t[rest], color="tab:red", linewidth=0.6)
        speed.axhline(np.degrees(timing.max_speed), color="0.5", linestyle=":", linewidth=0.8)
        speed.set_ylabel("fastest joint, °/s")
        speed.set_title(f"{label}: {t[-1]:.1f} s, {len(timing.rests)} rests inside")
        speed.legend(fontsize=7, loc="lower right")
        acceleration.step(t[:-1], np.degrees(timing.acceleration), where="post", color="tab:orange", linewidth=0.8)
        acceleration.axhline(np.degrees(timing.max_acceleration), color="0.5", linestyle=":", linewidth=0.8)
        acceleration.set_ylabel("cubic's largest, °/s²")
        if rows == 3 and timing.grasp_mm is not None:
            grasp = axes[2][column]
            grasp.plot(np.linspace(0.0, t[-1], len(timing.grasp_mm)), timing.grasp_mm, color="tab:green",
                       linewidth=0.8)
            grasp.set_ylabel("grasp off, mm")
        axes[rows - 1][column].set_xlabel("seconds")
    figure.suptitle(title)
    figure.savefig(out, dpi=110)


def _joint(names: Sequence[str], column: int) -> str:
    """A short name for a column: "L wrist_1", "R elbow"."""
    name = names[int(column)]
    side = "L " if name.startswith(LEFT) else "R " if name.startswith(RIGHT) else ""
    return side + name.removeprefix(f"{LEFT}_").removeprefix(f"{RIGHT}_").removeprefix("ur_arm_").removesuffix("_joint")
