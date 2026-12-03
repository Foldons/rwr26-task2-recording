#!/usr/bin/env python3
"""FALLBACK: split long continuous recordings into episodes after the fact.

Use this if the live auto-recorder misbehaves. Record long takes with the stock
keyboard_runner (Enter = start, ... work continuously for 2-4 min ..., Enter = stop,
save), synchronize them with upstream `syncronize_data.py`, then:

    python3 scripts/split_offline.py <synced_folder_or_files...> --out <dir> [--color red]

Uses the SAME segmentation logic and thresholds as the live recorder
(config/autorec.yaml), then trims and QCs every segment. Needs numpy + h5py only.
Keep long takes to a few minutes: synchronizing loads all frames into RAM.
"""
import argparse
import json
import sys
from pathlib import Path

import h5py
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from autorec.core import Segmenter, Thresholds  # noqa: E402
from autorec.qc import ARM_CMD, HAND_CMD, STATIC_HINTS, _walk, trim_and_qc  # noqa: E402


def find_segments(t, arm, hand, th: Thresholds):
    seg = Segmenter(th)
    out, open_t = [], None
    for i in range(len(t)):
        seg.add_arm(t[i], arm[i])
        seg.add_hand(t[i], hand[i])
        for a in seg.tick(t[i]):
            if a.kind == "open":
                open_t = t[i]
            elif a.kind == "save":
                out.append((open_t, t[i], a.motion_start, a.motion_end))
            elif a.kind == "discard":
                open_t = None
    if seg.state == "MOTION" and t[-1] - seg.motion_start >= th.min_episode_s:
        out.append((open_t, t[-1], seg.motion_start, t[-1]))  # take ended mid-episode
    return out


def write_slice(src: h5py.File, dst: Path, sl: slice, T: int):
    with h5py.File(dst, "w") as g:
        for k, v in src.attrs.items():
            g.attrs[k] = v
        for k, d in _walk(src).items():
            ts = d.shape and d.shape[0] == T and not any(s in k for s in STATIC_HINTS)
            g.create_dataset(k, data=d[sl] if ts else d[()])
            for ak, av in d.attrs.items():
                g[k].attrs[ak] = av


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--color", default="mixed")
    ap.add_argument("--config", default=str(REPO / "config" / "autorec.yaml"))
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    th = Thresholds.from_dict(cfg["thresholds"])
    files = []
    for p in map(Path, a.inputs):
        files += sorted(p.glob("*.h5")) if p.is_dir() else [p]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rej = out.parent / (out.name + "_rejected")
    manifest = out / "episodes.jsonl"
    n_ok = n_bad = 0
    for f in files:
        with h5py.File(f, "r") as h:
            T = len(h["timestamps"])
            t = h["timestamps"][()] / 1e9
            segs = find_segments(t, h[ARM_CMD][()], h[HAND_CMD][()], th)
            print(f"{f.name}: {T / h.attrs.get('sampling_frequency', 10):.0f}s -> {len(segs)} episodes")
            for j, (t0, t1, m0, m1) in enumerate(segs):
                i0 = int(np.searchsorted(t, t0 if t0 is not None else m0 - 1.0))
                i1 = int(np.searchsorted(t, t1, side="right"))
                ep = f"{f.stem}_seg{j:03d}_{a.color}"
                tmp = out / f".{ep}.tmp.h5"
                write_slice(h, tmp, slice(i0, i1), T)
                meta = {"color": a.color, "source": str(f), "segment_frames": [i0, i1],
                        "motion_s": round(m1 - m0, 2), "segment_reason": "offline split"}
                rep = trim_and_qc(tmp, out / f"{ep}.h5", meta, cfg["qc"])
                tmp.unlink()
                if not rep["ok"]:
                    rej.mkdir(exist_ok=True)
                    (out / f"{ep}.h5").replace(rej / f"{ep}.h5") if (out / f"{ep}.h5").exists() else None
                    n_bad += 1
                else:
                    n_ok += 1
                rep["status"] = "ok" if rep["ok"] else "rejected"
                with manifest.open("a") as m:
                    m.write(json.dumps(rep, default=str) + "\n")
                print(f"   {ep}: {rep['status']} {rep.get('duration_s')}s "
                      f"{'; '.join(rep['errors'] + rep['warnings'])}")
    print(f"\n{n_ok} ok, {n_bad} rejected -> {out}")


if __name__ == "__main__":
    main()
