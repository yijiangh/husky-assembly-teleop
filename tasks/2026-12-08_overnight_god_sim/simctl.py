#!/usr/bin/env python3
"""Sim-only jumps for the birrt_sim fake lab (domain 76): put a base or the arms where a skipped part would end.

  simctl.py state SERIAL                    joints (deg) of the robot's arms
  simctl.py base SERIAL X Y YAW_DEG         teleport the simulated base (husky_sim ~/teleport)
  simctl.py arms SERIAL JSON [SECONDS]      move arms straight to joints {name: rad}, no planning (one-point trajectory)
  simctl.py end MOVEMENT                    the process's target of a movement: joints, and the action's base (placed)
  simctl.py arms-to MOVEMENT [SECONDS]      arms of the movement's robot straight to its target joints
Run after `source env.sh`. Refuses any domain but 76.
"""
import json, math, os, sys, time
from pathlib import Path

assert os.environ.get("ROS_DOMAIN_ID") == "76", "only in the fake lab's domain 76"
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Pose2D
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

PROCESS = Path.home() / "husky_fake_lab_birrt/drive" / os.environ["FAKE_LAB_PROCESS"]
PLACEMENT = (-0.75, 0.0)  # the build's x, y in the run (Assembly > Build x y z)
SERIALS = {"robots/alice": "0804", "robots/belle": "0805", "robots/cindy": "0806"}
ARMS = {"0804": {"ur_arm_": "ur5e"}, "0805": {"ur_arm_": "ur5e"}, "0806": {"left_ur_arm_": "left_ur5e", "right_ur_arm_": "right_ur5e"}}


def movement(mid):
    for file in (PROCESS / "actions").glob("*.json"):
        data = json.loads(file.read_text())
        for m in data["movements"]:
            if m["id"] == mid:
                return data, m
    sys.exit(f"no movement {mid}")


def end_of(mid):
    action, m = movement(mid)
    robot = action["robot"]
    target = (m.get("target") or {}).get("robots", {}).get(robot) or {}
    start = (m.get("start") or {}).get("robots", {}).get(robot) or {}
    base = start.get("base")
    placed = None
    if base:
        yaw = math.degrees(2 * math.atan2(base[5], base[6]))
        placed = (base[0] + PLACEMENT[0], base[1] + PLACEMENT[1], yaw)
    return SERIALS[robot], target.get("joints"), placed


class Ctl(Node):
    def __init__(self):
        super().__init__("simctl")

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def state(self, serial):
        """Joints by their URDF names (the arm's prefix + the controller's name)."""
        got = {}
        subs = [self.create_subscription(JointState, f"/a200_{serial}/{ns}/joint_states",
                                         lambda msg, p=prefix: got.update({p + n: v for n, v in zip(msg.name, msg.position)}), 5)
                for prefix, ns in ARMS[serial].items()]
        self.spin(1.5)
        return got

    def base(self, serial, x, y, yaw_deg):
        pub = self.create_publisher(Pose2D, f"/a200_{serial}/husky_sim/teleport", 5)
        end = time.time() + 5
        while pub.get_subscription_count() == 0 and time.time() < end:
            self.spin(0.1)
        if pub.get_subscription_count() == 0:
            sys.exit("no husky_sim listens on teleport")
        pub.publish(Pose2D(x=float(x), y=float(y), theta=math.radians(float(yaw_deg))))
        self.spin(0.5)

    def arms(self, serial, joints, seconds=1.0):
        for prefix, ns in ARMS[serial].items():
            mine = {n: float(v) for n, v in joints.items() if n.startswith(prefix)}
            if not mine:
                continue
            now = {n: v for n, v in self.state(serial).items() if n.startswith(prefix)}
            missing = set(now) - set(mine)
            mine.update({n: now[n] for n in missing})
            pub = self.create_publisher(JointTrajectory, f"/a200_{serial}/{ns}/scaled_joint_trajectory_controller/joint_trajectory", 5)
            end = time.time() + 5
            while pub.get_subscription_count() == 0 and time.time() < end:
                self.spin(0.1)
            names = sorted(mine)
            sent = [n[len(prefix):] for n in names]
            point = JointTrajectoryPoint(positions=[mine[n] for n in names], velocities=[0.0] * len(names),
                                         time_from_start=Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9)))
            pub.publish(JointTrajectory(joint_names=sent, points=[point]))
            self.spin(0.3)
        self.spin(seconds + 1.0)
        after = self.state(serial)
        worst = max((abs(after.get(n, 9) - float(v)) for n, v in joints.items()), default=0.0)
        print(f"arms {serial}: largest joint error after the move {math.degrees(worst):.2f} deg")


def main():
    cmd, args = sys.argv[1], sys.argv[2:]
    if cmd == "end":
        serial, joints, base = end_of(args[0])
        print(json.dumps({"serial": serial, "joints": joints, "base_placed_xy_yawdeg": base}))
        return
    rclpy.init()
    ctl = Ctl()
    try:
        if cmd == "state":
            print(json.dumps({n: round(math.degrees(v), 1) for n, v in sorted(ctl.state(args[0]).items())}))
        elif cmd == "base":
            ctl.base(*args[:4]); print("base teleported")
        elif cmd == "arms":
            ctl.arms(args[0], json.loads(args[1]), float(args[2]) if len(args) > 2 else 1.0)
        elif cmd == "arms-load":
            # The loading posture of a bar: the first row of its saved carry.
            carry = PROCESS.parents[1] / "data_experiment/cdfm_planner_benchmark/prm" / f"{PROCESS.name}__{args[0]}" / "carry.json"
            data = json.loads(carry.read_text())
            ctl.arms("0806", dict(zip(data["joint_names"], data["path"][0])), float(args[1]) if len(args) > 1 else 3.0)
        elif cmd == "arms-to":
            serial, joints, _ = end_of(args[0])
            if not joints:
                sys.exit(f"{args[0]} has no target joints")
            # A held transfer ends next to the saved carry's end: the same pose, some joints whole turns away.
            action, _m = movement(args[0])
            carry = PROCESS.parents[1] / "data_experiment/cdfm_planner_benchmark/prm" / f"{PROCESS.name}__{action['bar'].split('/')[-1]}" / "carry.json"
            if args[0].endswith("_transfer") and carry.exists() and "--authored" not in args:
                data = json.loads(carry.read_text())
                last = dict(zip(data["joint_names"], data["path"][-1]))
                # ! The carry's own end row: the authored joints can be on another IK solution (B165: wrist flipped).
                joints = {n: last.get(n, v) for n, v in joints.items()}
            ctl.arms(serial, joints, float(args[1]) if len(args) > 1 and args[1] != "--authored" else 3.0)
        else:
            sys.exit(__doc__)
    finally:
        ctl.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
