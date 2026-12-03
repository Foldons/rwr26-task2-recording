#!/usr/bin/env python3
"""Convert bags left in <dataset>/_bags (e.g. after a crash) like the recorder would.

    python3 scripts/convert_leftover_bags.py ~/rwr26_data/<dataset> [--color red]

A bag from a crash may lack metadata.yaml; then run `ros2 bag reindex <bag>` first.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from autorec.worker import process_episode  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset_dir")
    ap.add_argument("--color", default=None, help="label if the bag name has none")
    ap.add_argument("--config", default=str(REPO / "config" / "autorec.yaml"))
    ap.add_argument("--logger_config", default="")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    lc = a.logger_config
    if not lc:
        from ament_index_python.packages import get_package_share_directory
        lc = os.path.join(get_package_share_directory("experiments"), "cfgs", "logger", "datacollection_right.yaml")
    logger_cfg = yaml.safe_load(open(lc))
    root = Path(a.dataset_dir).expanduser().resolve()
    freq = float(cfg.get("sampling_freq", 10))
    for bag in sorted(p for p in (root / "_bags").iterdir() if p.is_dir()):
        if not (bag / "metadata.yaml").exists():
            print(f"skip {bag.name}: no metadata.yaml (try: ros2 bag reindex {bag})")
            continue
        color = bag.name.rsplit("_", 1)[-1]
        if color not in ("red", "blue", "yellow", "mixed"):
            color = a.color or "mixed"
        ep = bag.name if bag.name.endswith(color) else f"{bag.name}_{color}"
        job = {"episode_id": ep, "bag_dir": str(bag), "raw_dir": str(root / "raw"),
               "processed_dir": str(root / f"processed_{int(freq)}hz"), "log_file": str(root / "worker.log"),
               "keep_raw": bool(cfg.get("keep_raw", False)), "sampling_freq": freq, "logger_cfg": logger_cfg,
               "qc_cfg": cfg["qc"], "meta": {"color": color, "segment_reason": "leftover bag"}}
        rep = process_episode(job)
        rep["status"] = "ok" if rep.get("ok") else "rejected"
        with (root / "episodes.jsonl").open("a") as m:
            m.write(json.dumps(rep, default=str) + "\n")
        print(f"{ep}: {rep['status']} {rep.get('errors', '')}")


if __name__ == "__main__":
    main()
