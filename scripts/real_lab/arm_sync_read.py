"""Read a bag recorded on the robot during two-arm motions: when each arm started, and the speed scaling.

Runs on the robot: doc/lab/arm_sync_test_manual.md copies it there.
"""
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
joints, scaling, accepted = {}, {}, {}
while reader.has_next():
    topic, data, received = reader.read_next()
    message = deserialize_message(data, types[topic])
    arm = 'left' if '/left_ur5e/' in topic else 'right'
    if topic.endswith('/joint_states'):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        joints.setdefault(arm, []).append([stamp, *message.position[:6]])
    elif topic.endswith('/speed_scaling'):
        scaling.setdefault(arm, []).append([received * 1e-9, message.data])
    elif topic.endswith('/_action/status'):
        for goal in message.status_list:
            accepted.setdefault(arm, set()).add(goal.goal_info.stamp.sec + goal.goal_info.stamp.nanosec * 1e-9)

onsets = {}
for arm, rows in sorted(joints.items()):
    rows = np.array(rows)
    time, angles = rows[:, 0], rows[:, 1:]
    rest = np.median(angles[:100], axis=0)
    noise = np.abs(angles[:100] - rest).max()
    limit = max(5 * noise, 1e-4)
    off = np.abs(angles - rest).max(axis=1) > limit
    moving = np.flatnonzero(off[:-5] & off[5:])
    if not len(moving):
        print(f'{arm}: {len(time)} joint states, never left its start pose (noise {noise * 1e3:.3f} mrad)')
        continue
    first = moving[0]
    # The joint that moves most at the start: sqrt(angle moved) grows as a line from the true start, if it starts
    # at a steady acceleration; the line's zero is the start.
    window = slice(first, first + 150)
    joint = np.abs(angles[window] - rest).max(axis=0).argmax()
    moved = np.abs(angles[window, joint] - rest[joint])
    early = (moved >= limit) & (moved <= 20 * limit)
    slope, zero = np.polyfit(time[window][early], np.sqrt(moved[early]), 1)
    onsets[arm] = -zero / slope
    steps = np.abs(np.diff(angles[first - 1:first + 100], axis=0)).max(axis=1)
    print(f'{arm}: first joint state off the start pose at {time[first]:.4f} s (over {limit * 1e3:.2f} mrad); '
          f'start by the fit {onsets[arm]:.4f} s; first step {steps[0] * 1e3:.3f} mrad, '
          f'largest step in the first 0.2 s {steps.max() * 1e3:.3f} mrad')
    before = [stamp for stamp in accepted.get(arm, ()) if stamp <= time[first]]
    if before:
        print(f'{arm}: its controller accepted the goal {(onsets[arm] - max(before)) * 1e3:.1f} ms before that start')
if len(onsets) == 2:
    print(f"start skew, left minus right: {(onsets['left'] - onsets['right']) * 1e3:.1f} ms")

for arm, rows in sorted(scaling.items()):
    rows = np.array(rows)
    print(f'{arm}: {len(rows)} speed scaling readings, {(len(rows) - 1) / (rows[-1, 0] - rows[0, 0]):.0f} Hz, '
          f'min {rows[:, 1].min():.2f} %, max {rows[:, 1].max():.2f} %, '
          f'longest gap {np.diff(rows[:, 0]).max() * 1e3:.0f} ms')
if len(scaling) == 2:
    merged = sorted([(time, 0, value) for time, value in scaling['left']]
                    + [(time, 1, value) for time, value in scaling['right']])
    latest, apart_since, stretches = [None, None], None, []
    for time, arm, value in merged:
        latest[arm] = value
        apart = None not in latest and abs(latest[0] - latest[1]) > 0.5
        if apart and apart_since is None:
            apart_since = time
        elif not apart and apart_since is not None:
            stretches.append(time - apart_since)
            apart_since = None
    longest = f', the longest {max(stretches) * 1e3:.0f} ms' if stretches else ''
    print(f'the two factors were over 0.5 % apart {len(stretches)} time(s){longest}')
