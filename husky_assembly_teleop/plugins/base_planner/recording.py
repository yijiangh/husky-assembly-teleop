"""
Recorded plan attempts and runs of the base planner: one run folder per attempt (`shared/recordings/runs.py`).

- Folder: <Drive root>/RECORDING_FOLDER/<experiment>/<date>_<time>_<robot>_<task or free>_<real|sim|offline>/
- experiment.json: the attempt's setup (experiment, task, robot, environment, conditions, algorithm and settings,
  start, target), its plan (found or not, why and its detail, time, length, clearance, notes) and its run once
  committed (outcome, controller), or null.
- plan.npz: the path and the floor around it; a failed plan's drawn way (`closest_poses`); with debug on, the
  search's drawings (`debug_<k>_segments`, `debug_<k>_points`, layer k named in the plan's `debug_layers`).
- recording.npz: the run's samples, per tick and per message (the plugin); simulated.npz: an offline attempt's
  follower traces, with the exact and deviated models (`save_simulated`).

! Record raw, decide later: the analysis recomputes every metric from these files.
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np

from ...shared.planner.planner_search import PlanResult
from ...shared.recordings.runs import load_description, run_folder, write_description
from ...world.base_collision import FLOOR_BOTTOM
from .path import densify
from .world import PlanningWorld

#: Recorded attempts, under the Drive root (`drive.py`); ! create it in Drive, it is never created here.
RECORDING_FOLDER = Path("data_experiment/base_planner")
#: The floor map saved with a plan: the box around start, target and path grown by FLOOR_PADDING metres, in cells of
#: FLOOR_CELL metres, of things from FLOOR_BOTTOM metres up (`world/base_collision.py`).
FLOOR_PADDING = 1.5
FLOOR_CELL = 0.05
#: The path's clearance is measured at poses this far apart, metres and radians.
CLEARANCE_SPACING = 0.05


def attempt_folder(recordings: Path, experiment: str, serial: str, task: str | None, environment: str) -> Path:
    """Make a new attempt's folder under the experiment, named by time, robot, task and where.

    Raises:
        OSError: If the recordings folder is missing or the folder cannot be made.
    """
    return run_folder(recordings, experiment, serial, task or "free", environment)


def save_plan(folder: Path, world: PlanningWorld | None, own: str, setup: dict, result: PlanResult,
              notes: list[str], layers: dict | None = None) -> None:
    """Measure the path's clearance and the floor around it, and write experiment.json and plan.npz. Worker thread.

    Args:
        folder: The attempt's folder (`attempt_folder`).
        world: The planning world as the search left it; None if the search never synced it (nothing measured).
        own: The robot planned for, by id.
        setup: What the main thread knew: experiment, task, robot, environment, conditions, algorithm, settings,
            start, target ("goal").
        result: The search's result.
        notes: The search's notes (`Debug.notes`).
        layers: The search's drawings by layer name (`Debug.layers`); None or empty saves none.

    Raises:
        OSError: If the files cannot be written.
    """
    path = result.path
    poses = np.empty((0, 3)) if path is None else np.asarray(path.points, dtype=float)
    plan = {"found": path is not None, "reason": result.reason, "detail": result.detail, "seconds": result.seconds,
            "direct": result.direct,
            "length": None if path is None else path.length, "duration": None if path is None else path.duration,
            "waypoints": len(poses), "clearance": None, "clearance_at": None, "notes": notes}
    arrays = {"path_poses": poses, "path_t": np.empty(0) if path is None else np.asarray(path.times),
              "path_speed_scale": np.empty(0) if path is None or path.speed_scale is None else path.speed_scale,
              "closest_poses": np.asarray(result.closest if result.closest else np.empty((0, 3)), dtype=float)}
    plan["debug_layers"] = list(layers or {})
    for k, layer in enumerate((layers or {}).values()):
        arrays[f"debug_{k}_segments"] = np.asarray(layer.segments, dtype=float).reshape(-1, 2, 2)
        arrays[f"debug_{k}_points"] = np.asarray(layer.points, dtype=float).reshape(-1, 2)
    if world is not None and world.mirror is not None:
        if path is not None:
            started = time.time()
            points = [tuple(poses[0])] + densify([tuple(pose) for pose in poses], CLEARANCE_SPACING, CLEARANCE_SPACING)
            plan["clearance"], plan["clearance_at"] = world.clearance(own, points)
            plan["clearance_seconds"] = time.time() - started
        corners = np.vstack([np.array([setup["start"][:2], setup["goal"][:2]]), poses[:, :2]])
        low = corners.min(axis=0) - FLOOR_PADDING
        shape = tuple(int(math.ceil(size / FLOOR_CELL)) + 1 for size in corners.max(axis=0) + FLOOR_PADDING - low)
        arrays.update(floor_heights=world.floor_heights(own, low, FLOOR_CELL, shape, FLOOR_BOTTOM).astype(np.float32),
                      floor_low=low, floor_cell=np.float64(FLOOR_CELL))
    np.savez_compressed(folder / "plan.npz", **arrays)
    write_description(folder, {**setup, "plan": plan, "run": None})


def save_simulated(folder: Path, follower_model: str, drives: list) -> None:
    """Write an attempt's simulated drives (`follow.model_groups`) to simulated.npz and its experiment.json.

    Args:
        folder: The attempt's folder, with its experiment.json.
        follower_model: The follower's robot model, by name.
        drives: (group, true xICR, trace, why not finished) per drive.
    """
    np.savez_compressed(folder / "simulated.npz", **{f"trace_{k}": drive[2] for k, drive in enumerate(drives)})
    description = load_description(folder)
    description["simulated"] = {"follower_model": follower_model,
                                "drives": [{"group": group, "xicr": x_icr, "not_finished": why}
                                           for group, x_icr, _, why in drives]}
    write_description(folder, description)


def load_plan_arrays(folder: Path) -> dict | None:
    """An attempt's plan.npz arrays; None if it has none."""
    if not (folder / "plan.npz").is_file():
        return None
    with np.load(folder / "plan.npz") as data:
        return {key: data[key] for key in data.files}
