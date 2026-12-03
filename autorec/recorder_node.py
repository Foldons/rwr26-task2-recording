#!/usr/bin/env python3
"""Hands-free demonstration recorder for RWR26 Task 2.

Replaces the keyboard_runner start/stop/save loop. Records the same topics as
the upstream logger (datacollection_right.yaml), but:
  * splits episodes automatically when the operator rests (see autorec/core.py),
  * never blocks: each finished episode is converted/synchronized/QC'd in a
    background process while the next one is already recording,
  * keeps a manifest (episodes.jsonl) and a session file (session.json).

Run it next to `record_demonstration.launch.py enable_keyboard_runner:=false`
(the upstream logger node in that launch stays idle) and the keyboard_runner
used ONLY for teleop pause/resume. See README.md.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import json
import multiprocessing as mp
import os
import queue
import select
import shutil
import subprocess
import sys
import termios
import threading

import tty
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
os.environ["PYTHONPATH"] = f"{REPO}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"

import importlib  # noqa: E402

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import rosbag2_py  # noqa: E402
import yaml  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from autorec.core import Segmenter, Thresholds  # noqa: E402
from autorec.worker import process_episode  # noqa: E402

ARM_CMD_TOPIC = "/right/arm/end_effector_pose_cmd"
HAND_CMD_TOPIC = "/right/hand/policy_output"
COLORS = {"r": "red", "b": "blue", "y": "yellow", "m": "mixed"}
STATIC_HINTS = ("intrinsics", "extrinsics", "projection")

HELP = """keys:  [r]ed [b]lue [y]ellow [m]ixed = colour label | [space] pause/resume auto-recording
       [x] abort current attempt | [s] save current episode now | [d] discard LAST saved episode
       [h] set home = current pose | [H] clear home | [v] live speeds | [?] help | [q] quit"""


def import_msg(type_name: str):
    mod, cls = type_name.rsplit(".", 1)
    return getattr(importlib.import_module(mod), cls)


class KeyReader:
    """Single-key reads from the terminal without Enter (falls back to line mode)."""

    def __init__(self):
        self.q: "queue.Queue[str]" = queue.Queue()
        self.fd = sys.stdin.fileno() if sys.stdin.isatty() else None
        self.old = termios.tcgetattr(self.fd) if self.fd is not None else None
        if self.fd is not None:
            tty.setcbreak(self.fd)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            if self.fd is not None:
                r, _, _ = select.select([sys.stdin], [], [], 0.2)
                if r:
                    self.q.put(sys.stdin.read(1))
            else:
                line = sys.stdin.readline()
                if not line:
                    return
                for ch in line.strip() or " ":
                    self.q.put(ch)

    def restore(self):
        if self.fd is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


class AutoRecorder(Node):
    def __init__(self, args):
        super().__init__("autorec")
        self.args = args
        cfg = yaml.safe_load(Path(args.config).read_text())
        self.cfg = cfg
        self.th = Thresholds.from_dict(cfg.get("thresholds", {}))
        self.seg = Segmenter(self.th, save_on_teleop_stop=cfg.get("save_on_teleop_stop", False))

        logger_cfg_path = args.logger_config
        if not logger_cfg_path:
            from ament_index_python.packages import get_package_share_directory
            logger_cfg_path = os.path.join(get_package_share_directory("experiments"),
                                           "cfgs", "logger", "datacollection_right.yaml")
        self.logger_cfg = yaml.safe_load(Path(logger_cfg_path).read_text())
        self.topics = self.logger_cfg["topics_and_types"]

        self.color = COLORS[args.color[0]] if args.color else "mixed"
        self.root = Path(args.root).expanduser().resolve() / args.dataset
        self.freq = float(cfg.get("sampling_freq", 10))
        self.bag_dir = self.root / "_bags"
        self.raw_dir = self.root / "raw"
        self.proc_dir = self.root / f"processed_{int(self.freq)}hz"
        self.discard_dir = self.root / f"processed_{int(self.freq)}hz_discarded"
        for d in (self.bag_dir, self.proc_dir, self.discard_dir):
            d.mkdir(parents=True, exist_ok=True)
        self.manifest = self.root / "episodes.jsonl"
        self.session_file = self.root / "session.json"
        self._leftover_bags()

        self.writer = None
        self.cur_ep = None
        self.ep_counter = self._count_existing()
        self.latched = {}          # topic -> (type_name, serialized) for intrinsics
        self.lock = threading.Lock()
        self.futures = {}          # ep_id -> Future
        self.discard_pending = set()
        self.last_saved = None
        self.stats = {"ok": 0, "rejected": 0, "discarded": 0}
        self.last_report = ""
        self.verbose = False
        self.disk_paused = False
        self.pool = cf.ProcessPoolExecutor(max_workers=int(cfg.get("workers", 2)),
                                           mp_context=mp.get_context("spawn"))

        for topic, type_name in self.topics.items():
            self._subscribe(topic, type_name)
        for topic, type_name in ((ARM_CMD_TOPIC, "geometry_msgs.msg.PoseStamped"),
                                 (HAND_CMD_TOPIC, "std_msgs.msg.Float32MultiArray")):
            if topic not in self.topics:
                self._subscribe(topic, type_name, record=False)

        self.keys = KeyReader()
        self.create_timer(0.05, self._tick)
        self.create_timer(0.5, self._status)
        self.create_timer(5.0, self._check_disk)
        self._write_session()
        self._say("recorder ready")
        print(HELP)
        print(f"dataset dir: {self.root}\ntraining dir (RWR_IL_DATA_DIR): {self.proc_dir}\n")

    # ------------------------------------------------------------------ setup
    def _leftover_bags(self):
        left = [p for p in self.bag_dir.iterdir() if p.is_dir()]
        if left:
            print(f"WARNING: {len(left)} unconverted bag(s) in {self.bag_dir} from a previous run. "
                  f"Convert them with scripts/convert_leftover_bags.py or delete them.")

    def _count_existing(self) -> int:
        if not self.manifest.exists():
            return 0
        return sum(1 for _ in self.manifest.open())

    def _write_session(self):
        info = {
            "dataset": self.args.dataset, "operator": self.args.operator,
            "started": datetime.now().isoformat(timespec="seconds"),
            "thresholds": self.th.__dict__, "config": self.cfg,
            "home_pose": None if self.seg.home is None else self.seg.est.last_pose().tolist(),
            "notes": self.args.notes,
        }
        try:
            info["repo_commit"] = subprocess.run(["git", "-C", str(REPO), "rev-parse", "--short", "HEAD"],
                                                 capture_output=True, text=True).stdout.strip()
        except Exception:
            pass
        old = json.loads(self.session_file.read_text()) if self.session_file.exists() else {}
        sessions = old.get("sessions", []) if isinstance(old, dict) else []
        if getattr(self, "_session_idx", None) is None:
            sessions.append(info)
            self._session_idx = len(sessions) - 1
        else:
            sessions[self._session_idx].update(home_pose=info["home_pose"], thresholds=info["thresholds"])
        self.session_file.write_text(json.dumps({"sessions": sessions}, indent=2))

    def _subscribe(self, topic, type_name, record=True):
        cls = import_msg(type_name)
        qos = QoSProfile(depth=10)
        if cls is Image:
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        elif any(h in topic for h in STATIC_HINTS):
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        def cb(msg, topic=topic, type_name=type_name, record=record):
            now = self.get_clock().now()
            t = now.nanoseconds * 1e-9
            if topic == ARM_CMD_TOPIC:
                p, o = msg.pose.position, msg.pose.orientation
                self.seg.add_arm(t, [p.x, p.y, p.z, o.x, o.y, o.z, o.w])
            elif topic == HAND_CMD_TOPIC:
                self.seg.add_hand(t, msg.data)
            if not record:
                return
            data = serialize_message(msg)
            if any(h in topic for h in STATIC_HINTS):
                self.latched[topic] = (type_name, data)
            if self.writer is not None:
                self.writer.write(topic, data, now.nanoseconds)

        self.create_subscription(cls, topic, cb, qos)

    # ------------------------------------------------------------------ bags
    def _open(self):
        self.ep_counter += 1
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.cur_ep = f"{self.args.dataset}_{stamp}_{self.ep_counter:04d}"
        path = self.bag_dir / self.cur_ep
        shutil.rmtree(path, ignore_errors=True)
        w = rosbag2_py.SequentialWriter()
        w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"),
               rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                           output_serialization_format="cdr"))
        for i, (topic, type_name) in enumerate(self.topics.items(), 1):
            md = dict(name=topic, type=type_name.replace(".msg.", "/msg/"), serialization_format="cdr")
            try:
                tm = rosbag2_py.TopicMetadata(id=i, **md)
            except TypeError:  # Humble has no id argument
                tm = rosbag2_py.TopicMetadata(**md)
            w.create_topic(tm)
        now = self.get_clock().now().nanoseconds
        for topic, (_, data) in self.latched.items():
            w.write(topic, data, now)
        self.writer = w

    def _close(self):
        w, self.writer = self.writer, None
        if w is not None and hasattr(w, "close"):
            w.close()
        del w  # rosbag2 finalizes metadata.yaml on destruction
        return self.bag_dir / self.cur_ep if self.cur_ep else None

    def _discard(self):
        path = self._close()
        if path:
            shutil.rmtree(path, ignore_errors=True)
        self.ep_counter -= 1
        self.cur_ep = None

    def _save(self, act):
        ep = f"{self.cur_ep}_{self.color}"
        path = self._close()
        self.cur_ep = None
        if path is None:
            return
        final_bag = path.with_name(ep)
        path.rename(final_bag)
        meta = {"color": self.color, "dataset": self.args.dataset, "operator": self.args.operator,
                "recorded_at": datetime.now().isoformat(timespec="seconds"),
                "segment_reason": act.reason,
                "motion_s": round(act.motion_end - act.motion_start, 2) if act.motion_start else None}
        job = {"episode_id": ep, "bag_dir": str(final_bag), "raw_dir": str(self.raw_dir),
               "processed_dir": str(self.proc_dir), "log_file": str(self.root / "worker.log"),
               "keep_raw": bool(self.cfg.get("keep_raw", False)), "sampling_freq": self.freq,
               "logger_cfg": self.logger_cfg, "qc_cfg": self.cfg["qc"], "meta": meta}
        fut = self.pool.submit(process_episode, job)
        with self.lock:
            self.futures[ep] = fut
            self.last_saved = ep
        fut.add_done_callback(lambda f, ep=ep: self._done(ep, f))
        self._bell()
        self._say(f"saved {self.stats['ok'] + self.stats['rejected'] + 1}")
        self.get_logger().info(f"episode {ep} saved ({meta['motion_s']}s motion), converting in background")

    def _done(self, ep, fut):
        try:
            rep = fut.result()
        except Exception as e:
            rep = {"episode_id": ep, "ok": False, "errors": [repr(e)]}
        with self.lock:
            self.futures.pop(ep, None)
            discarded = ep in self.discard_pending
            if discarded:
                self.discard_pending.discard(ep)
                self._move_to_discard(rep.get("file"))
                rep["status"] = "discarded"
                self.stats["discarded"] += 1
            else:
                rep["status"] = "ok" if rep.get("ok") else "rejected"
                self.stats["ok" if rep.get("ok") else "rejected"] += 1
            with self.manifest.open("a") as m:
                m.write(json.dumps(rep, default=str) + "\n")
        if not discarded:
            if rep.get("ok"):
                w = ("  warn: " + "; ".join(rep["warnings"])) if rep.get("warnings") else ""
                self.last_report = f"OK {ep} {rep.get('duration_s')}s{w}"
            else:
                self.last_report = f"REJECTED {ep}: {'; '.join(rep.get('errors', []))}"
                self._say("episode rejected")

    def _move_to_discard(self, file):
        if file and Path(file).exists():
            Path(file).replace(self.discard_dir / Path(file).name)

    def _discard_last(self):
        with self.lock:
            ep = self.last_saved
            if ep is None:
                print("\nnothing to discard")
                return
            self.last_saved = None
            if ep in self.futures:
                self.discard_pending.add(ep)
            else:
                f = self.proc_dir / f"{ep}.h5"
                self._move_to_discard(str(f))
                self.stats["ok"] = max(0, self.stats["ok"] - 1)
                self.stats["discarded"] += 1
                with self.manifest.open("a") as m:
                    m.write(json.dumps({"episode_id": ep, "status": "discarded_after"}) + "\n")
        print(f"\ndiscarded {ep}")
        self._say("discarded")

    # ------------------------------------------------------------------ loop
    def _apply(self, acts):
        for a in acts:
            if a.kind == "open":
                self._open()
            elif a.kind == "save":
                self._save(a)
            elif a.kind == "discard":
                if self.writer is not None:
                    self._discard()
            elif a.kind == "warn":
                print(f"\nWARNING: {a.reason}")
                self._bell()

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while not self.keys.q.empty():
            self._key(self.keys.q.get(), now)
        self._apply(self.seg.tick(now))

    def _key(self, k, now):
        if k in COLORS:
            self.color = COLORS[k]
            print(f"\ncolour label -> {self.color}")
            self._say(self.color)
        elif k == " ":
            if self.seg.user_paused:
                self._apply(self.seg.cmd_resume(now))
                print("\nauto-recording RESUMED")
                self._say("recording resumed")
            else:
                self._apply(self.seg.cmd_pause(now))
                print("\nauto-recording PAUSED (teleop still runs)")
                self._say("recording paused")
        elif k == "x":
            self._apply(self.seg.cmd_abort(now))
            print("\ncurrent attempt discarded")
            self._say("aborted")
        elif k == "s":
            self._apply(self.seg.cmd_split(now))
        elif k == "d":
            self._discard_last()
        elif k == "h":
            home = self.seg.set_home()
            if home is None:
                print("\nno arm command received yet - start teleop first")
            else:
                print(f"\nhome set at {np.round(self.seg.est.last_pose(), 4).tolist()} "
                      f"(radius {self.th.home_radius} m; saved to session.json - reuse as arm_init_pose)")
                self._write_session()
        elif k == "H":
            self.seg.clear_home()
            print("\nhome cleared")
        elif k == "v":
            self.verbose = not self.verbose
        elif k == "?":
            print("\n" + HELP)
        elif k == "q":
            raise KeyboardInterrupt

    def _status(self):
        s = self.seg
        pos, rot, hand = s.last_speeds
        with self.lock:
            q = len(self.futures)
        now = self.get_clock().now().nanoseconds * 1e-9
        st = "PAUSED" if s.user_paused else (s.state if s.state != "IDLE" else "IDLE (teleop off)")
        if s.state == "MOTION" and s.motion_start:
            st += f" {now - s.motion_start:4.1f}s"
        line = (f"[{st:<16}] {self.color:<6} ok={self.stats['ok']} rej={self.stats['rejected']} "
                f"disc={self.stats['discarded']} queue={q} free={self._free_gb():.0f}GB")
        if self.verbose:
            th = self.th
            line += (f" | v={pos*100:4.1f}cm/s ({th.still_pos_speed*100:.1f}/{th.move_pos_speed*100:.1f})"
                     f" w={rot:4.2f} ({th.still_rot_speed}/{th.move_rot_speed})"
                     f" hand={hand:4.2f} ({th.still_hand_speed}/{th.move_hand_speed})")
            if s.home is not None and s.est.last_pos() is not None:
                line += f" home_d={np.linalg.norm(s.est.last_pos() - s.home)*100:.0f}cm"
        if self.last_report:
            print("\n" + self.last_report)
            self.last_report = ""
        if q > 4:
            line += "  !! conversion backlog - slow down"
        sys.stdout.write("\r\033[K" + line)
        sys.stdout.flush()

    def _free_gb(self):
        return shutil.disk_usage(self.root).free / 1e9

    def _check_disk(self):
        free = self._free_gb()
        lim = self.cfg.get("min_free_gb", 20)
        if free < lim and not self.seg.user_paused:
            self.disk_paused = True
            self._apply(self.seg.cmd_pause(self.get_clock().now().nanoseconds * 1e-9))
            print(f"\nDISK ALMOST FULL ({free:.0f} GB) - recording paused. Offload data "
                  f"(scripts/offload.sh), then press space.")
            self._say("disk full, recording paused")
        elif free < 2 * lim:
            print(f"\nlow disk: {free:.0f} GB free")

    def _bell(self):
        sys.stdout.write("\a")
        sys.stdout.flush()

    def _say(self, text):
        if self.args.speak and shutil.which("spd-say"):
            subprocess.Popen(["spd-say", "-r", "20", text], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)

    def shutdown(self):
        if self.writer is not None:
            if self.seg.state == "MOTION":
                print("\nquitting mid-episode: current attempt discarded")
            self._discard()
        with self.lock:
            n = len(self.futures)
        if n:
            print(f"\nwaiting for {n} conversion(s) to finish...")
        self.pool.shutdown(wait=True)
        self.keys.restore()
        print(f"\nsession done: ok={self.stats['ok']} rejected={self.stats['rejected']} "
              f"discarded={self.stats['discarded']}\ntraining data: {self.proc_dir}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", required=True, help="folder name, e.g. red_s1 or mixed_s2")
    ap.add_argument("--root", default="~/rwr26_data", help="base data directory")
    ap.add_argument("--color", default="mixed", help="initial colour label: red|blue|yellow|mixed")
    ap.add_argument("--operator", default="", help="who wears the glove")
    ap.add_argument("--notes", default="", help="free text stored in session.json")
    ap.add_argument("--config", default=str(REPO / "config" / "autorec.yaml"))
    ap.add_argument("--logger_config", default="", help="default: experiments/cfgs/logger/datacollection_right.yaml")
    ap.add_argument("--speak", action="store_true", help="spoken feedback via spd-say")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = AutoRecorder(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
