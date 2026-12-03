#!/usr/bin/env python3
"""Pre-recording check: ROS env, topic rates, Franka controller links, disk, camera config.

Run with the record stack launched and teleop RUNNING (glove moving) for the
command topics to show up. Read-only: it only subscribes.
    python3 scripts/preflight.py [--seconds 5] [--root ~/rwr26_data]
"""
import argparse
import importlib
import os
import shutil
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

EXPECT_HZ = {  # rough minimum rates
    "/right/arm/end_effector_pose": 50, "/right/arm/end_effector_pose_cmd": 20,
    "/right/hand/joint_position_from_motor": 20, "/right/hand/policy_output": 20,
    "/oakd_front_view/color": 15, "/oakd_wrist_view/color": 15,
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=5)
    ap.add_argument("--root", default="~/rwr26_data")
    ap.add_argument("--logger_config", default="")
    a = ap.parse_args()
    bad = []

    print("== environment")
    for k, want in (("ROS_DOMAIN_ID", "7"), ("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")):
        v = os.environ.get(k)
        print(f"  {k}={v}" + ("" if v == want else f"   <-- quick guide says {want}"))
        if v != want:
            bad.append(f"{k} is {v}, expected {want}")
    root = Path(a.root).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(root).free / 1e9
    print(f"  free disk at {root}: {free:.0f} GB  (~1 GB per 10 s of recording while converting)")
    if free < 60:
        bad.append(f"only {free:.0f} GB free")

    from ament_index_python.packages import get_package_share_directory
    try:
        share = get_package_share_directory("experiments")
        cam_cfg = Path(share) / "cfgs" / "cams" / "cube_sorting_task.yaml"
        print(f"== camera config {cam_cfg}\n  " + cam_cfg.read_text().replace("\n", "\n  "))
    except Exception as e:
        share = None
        bad.append(f"experiments package not found ({e}) - workspace not sourced/built?")
    if not a.logger_config and share is None:
        raise SystemExit("pass --logger_config (experiments package missing)")
    cfg_path = a.logger_config or os.path.join(share, "cfgs", "logger", "datacollection_right.yaml")
    topics = yaml.safe_load(Path(cfg_path).read_text())["topics_and_types"]

    # before we subscribe ourselves, so our own subscription is not counted
    print("== Franka controller links (the NUC controller must publish the pose and subscribe to the command)")
    for topic, role in (("/right/arm/end_effector_pose", "Publisher count"),
                        ("/right/arm/end_effector_pose_cmd", "Subscription count")):
        out = subprocess.run(["ros2", "topic", "info", topic], capture_output=True, text=True).stdout
        line = next((l for l in out.splitlines() if role in l), f"{role}: ?")
        print(f"  {topic}: {line.strip()}")
        if line.strip().endswith(": 0") or "?" in line:
            bad.append(f"{topic}: {line.strip()}")

    rclpy.init()
    node = rclpy.create_node("autorec_preflight")
    counts = {t: 0 for t in topics}
    shapes = {}
    for topic, tn in topics.items():
        mod, cls = tn.rsplit(".", 1)
        C = getattr(importlib.import_module(mod), cls)
        qos = QoSProfile(depth=10)
        if C is Image:
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        if "intrinsics" in topic:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        def cb(msg, topic=topic):
            counts[topic] += 1
            if hasattr(msg, "height") and hasattr(msg, "encoding"):
                shapes[topic] = f"{msg.width}x{msg.height} {msg.encoding}"
            elif hasattr(msg, "data") and hasattr(msg.data, "__len__"):
                shapes[topic] = f"len {len(msg.data)}"
        node.create_subscription(C, topic, cb, qos)
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)

    print(f"== topic rates over {a.seconds:.0f}s")
    for t, c in counts.items():
        hz = c / a.seconds
        need = EXPECT_HZ.get(t)
        flag = ""
        if "intrinsics" in t:
            flag = "" if c else "  <-- no intrinsics (ok for training, needed for projections)"
        elif need and hz < need:
            flag = f"  <-- expected >= {need} Hz"
            if t.endswith("_cmd") or t.endswith("policy_output"):
                flag += " (is teleop running + glove moving?)"
            bad.append(f"{t} at {hz:.1f} Hz")
        print(f"  {hz:6.1f} Hz  {t}  {shapes.get(t, '')}{flag}")

    node.destroy_node()
    rclpy.shutdown()

    print("\n== RESULT: " + ("ALL GOOD" if not bad else "CHECK:\n  - " + "\n  - ".join(bad)))


if __name__ == "__main__":
    main()
