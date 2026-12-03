#!/usr/bin/env python3
"""DRY RUN ONLY: publish synthetic teleop data (arm, hand, 2 cameras) to test the recorder
without any hardware.

SAFETY: it publishes on /right/arm/end_effector_pose_cmd, which the real Franka
controller listens to. Therefore it forces ROS_LOCALHOST_ONLY=1 and refuses to run on
ROS_DOMAIN_ID 7 (the robot domain). Run the recorder in the same shell environment:

    export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
    python3 scripts/fake_teleop.py --cycles 3 &
    python3 autorec/recorder_node.py --dataset dryrun --root /tmp/autorec_dry
"""
import argparse
import os
import sys

if os.environ.get("ROS_DOMAIN_ID", "0") in ("7", ""):
    sys.exit("refusing: ROS_DOMAIN_ID is 7/unset (robot domain). export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1")
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import Float32MultiArray  # noqa: E402

HOME = np.array([0.5, 0.0, 0.3])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=3, help="relocations to simulate")
    ap.add_argument("--rest", type=float, default=3.0)
    ap.add_argument("--move", type=float, default=6.0)
    ap.add_argument("--img", default="160x90", help="WxH of the fake images (real: 960x540)")
    a = ap.parse_args()
    W, H = map(int, a.img.split("x"))
    rclpy.init()
    n = rclpy.create_node("fake_teleop")
    be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    pubs = {
        "cmd": n.create_publisher(PoseStamped, "/right/arm/end_effector_pose_cmd", 10),
        "obs": n.create_publisher(PoseStamped, "/right/arm/end_effector_pose", 10),
        "hcmd": n.create_publisher(Float32MultiArray, "/right/hand/policy_output", 10),
        "hobs": n.create_publisher(Float32MultiArray, "/right/hand/joint_position_from_motor", 10),
        "front": n.create_publisher(Image, "/oakd_front_view/color", be),
        "wrist": n.create_publisher(Image, "/oakd_wrist_view/color", be),
    }
    try:
        from ingress.msg import CameraIntrinsics
        lat = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for cam in ("front", "wrist"):
            p = n.create_publisher(CameraIntrinsics, f"/oakd_{cam}_view/intrinsics", lat)
            m = CameraIntrinsics()
            m.fx, m.fy, m.cx, m.cy = 500.0, 500.0, W / 2, H / 2
            p.publish(m)
            pubs[f"intr_{cam}"] = p
    except ImportError:
        pass
    plan = [("rest", a.rest)] + [("move", a.move), ("rest", a.rest)] * a.cycles
    ends = np.cumsum([d for _, d in plan])
    t0 = n.get_clock().now().nanoseconds * 1e-9
    rng = np.random.default_rng(0)
    state = {"p": HOME.copy(), "g": 0.0}

    def phase(t):
        i = int(np.searchsorted(ends, t, side="right"))
        if i >= len(plan):
            return None
        start = ends[i - 1] if i else 0.0
        return plan[i][0], (t - start) / plan[i][1]

    def arm_cb():
        t = n.get_clock().now().nanoseconds * 1e-9 - t0
        ph = phase(t)
        if ph is None:
            print("fake_teleop: plan finished (teleop now 'paused')", flush=True)
            raise SystemExit
        kind, u = ph
        s = np.sin(np.pi * u) if kind == "move" else 0.0
        state["p"] = HOME + s * np.array([0.15, 0.2, -0.15]) + rng.normal(0, 3e-4, 3)
        state["g"] = 1.2 * s ** 2
        for key, off in (("cmd", 0.0), ("obs", 0.002)):
            m = PoseStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (state["p"] + off).tolist()
            m.pose.orientation.w = 1.0
            pubs[key].publish(m)
        for key, k in (("hcmd", 1.0), ("hobs", 0.9)):
            pubs[key].publish(Float32MultiArray(data=(np.full(17, state["g"] * k)).astype(np.float32).tolist()))

    def cam_cb():
        for key in ("front", "wrist"):
            img = np.full((H, W, 3), 60, np.uint8)
            x = int((state["p"][1] + 0.3) / 0.6 * (W - 10))
            img[H // 3: H // 3 + 10, max(0, x): x + 10] = (200, 30, 30)
            img += rng.integers(0, 8, img.shape, dtype=np.uint8)
            m = Image(height=H, width=W, encoding="rgb8", step=W * 3, data=img.tobytes())
            m.header.stamp = n.get_clock().now().to_msg()
            pubs[key].publish(m)

    n.create_timer(1 / 60, arm_cb)
    n.create_timer(1 / 30, cam_cb)
    print(f"fake_teleop: {a.cycles} cycles, {ends[-1]:.0f}s, domain {os.environ['ROS_DOMAIN_ID']}", flush=True)
    try:
        rclpy.spin(n)
    except (SystemExit, KeyboardInterrupt):
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
