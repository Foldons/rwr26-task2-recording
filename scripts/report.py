#!/usr/bin/env python3
"""Summarize a dataset and (optionally) render a contact sheet for fast visual review.

    python3 scripts/report.py ~/rwr26_data/<dataset>            # table + per-colour counts
    python3 scripts/report.py ~/rwr26_data/<dataset> --sheet     # + contact_sheet.jpg
    python3 scripts/report.py ~/rwr26_data/<dataset> --discard EP_ID [EP_ID ...]

The contact sheet shows, per episode, front view at start / middle / end and the
wrist view in the middle. Scan it for: cube not on the slope at the end,
wrong colour target, occlusions, arena moved. Discard bad ones with --discard.
Works anywhere with numpy + h5py (+ opencv for --sheet).
"""
import argparse
import collections
import json
from pathlib import Path

import h5py
import numpy as np

FRONT = "observations/images/oakd_front_view/color"
WRIST = "observations/images/oakd_wrist_view/color"


def load_manifest(root: Path):
    reps = {}
    m = root / "episodes.jsonl"
    if m.exists():
        for line in m.open():
            r = json.loads(line)
            reps.setdefault(r["episode_id"], {}).update(r)
    return reps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset_dir")
    ap.add_argument("--sheet", action="store_true")
    ap.add_argument("--last", type=int, default=0, help="only the last N episodes on the sheet")
    ap.add_argument("--discard", nargs="*", default=[])
    a = ap.parse_args()
    root = Path(a.dataset_dir).expanduser()
    proc = sorted(root.glob("processed_*hz"))
    proc = [p for p in proc if p.is_dir()]
    if not proc:
        raise SystemExit(f"no processed_*hz folder in {root}")
    proc = proc[0]

    if a.discard:
        dd = proc.parent / (proc.name + "_discarded")
        dd.mkdir(exist_ok=True)
        for ep in a.discard:
            f = proc / (ep if ep.endswith(".h5") else ep + ".h5")
            if f.exists():
                f.replace(dd / f.name)
                with (root / "episodes.jsonl").open("a") as m:
                    m.write(json.dumps({"episode_id": f.stem, "status": "discarded_after"}) + "\n")
                print(f"discarded {f.stem}")
            else:
                print(f"not found: {f}")

    files = sorted(proc.glob("*.h5"))
    reps = load_manifest(root)
    by_color = collections.Counter()
    dur = collections.defaultdict(float)
    warn = 0
    print(f"{'episode':<48} {'colour':<7} {'dur':>5}  warnings")
    for f in files:
        with h5py.File(f, "r") as h:
            c = h.attrs.get("color", "?")
            c = c.decode() if isinstance(c, bytes) else c
            d = len(h["timestamps"]) / float(h.attrs.get("sampling_frequency", 10))
        r = reps.get(f.stem, {})
        w = "; ".join(r.get("warnings", []))
        warn += bool(w)
        by_color[c] += 1
        dur[c] += d
        print(f"{f.stem:<48} {c:<7} {d:5.1f}  {w}")
    rej = list(proc.parent.glob(proc.name + "_rejected/*.h5"))
    dis = list(proc.parent.glob(proc.name + "_discarded/*.h5"))
    print(f"\n{len(files)} usable episodes in {proc}  ({warn} with warnings, {len(rej)} rejected, {len(dis)} discarded)")
    for c, n in sorted(by_color.items()):
        print(f"  {c:<7} {n:4d} episodes  {dur[c] / 60:5.1f} min  mean {dur[c] / n:4.1f}s")
    if len(by_color) > 1:
        lo, hi = min(by_color.values()), max(by_color.values())
        if hi > 1.3 * lo:
            print(f"  !! colours unbalanced ({lo} vs {hi}) - handout: balance colours for subtask 2")

    if a.sheet and files:
        import cv2
        sel = files[-a.last:] if a.last else files
        rows = []
        for f in sel:
            with h5py.File(f, "r") as h:
                n = len(h[FRONT])
                tiles = [h[FRONT][i] for i in (0, n // 2, n - 1)] + [h[WRIST][n // 2]]
            tiles = [cv2.resize(np.asarray(t), (240, 135)) for t in tiles]
            row = np.concatenate(tiles, axis=1)
            row = cv2.cvtColor(row, cv2.COLOR_RGB2BGR)
            cv2.putText(row, f.stem[-40:], (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
            rows.append(row)
        out = root / "contact_sheet.jpg"
        cv2.imwrite(str(out), np.concatenate(rows, axis=0), [cv2.IMWRITE_JPEG_QUALITY, 80])
        print(f"contact sheet: {out}")


if __name__ == "__main__":
    main()
