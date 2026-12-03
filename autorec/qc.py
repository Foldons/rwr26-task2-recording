"""Trim idle frames and quality-check synchronized episode files.

Works on the output of upstream `syncronize_data.py` (keys like
`right/actions_arm`, `observations/right/qpos_arm`,
`observations/images/oakd_front_view/color`, `timestamps`).
Only needs numpy + h5py, so it also runs on the training server.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Dict, Optional

import h5py
import numpy as np

ARM_CMD = "right/actions_arm"
ARM_OBS = "observations/right/qpos_arm"
HAND_CMD = "right/actions_hand"
HAND_OBS = "observations/right/qpos_hand"
IMG_PREFIX = "observations/images"
STATIC_HINTS = ("intrinsics", "extrinsics", "projection")


def _quat_angles(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    d = np.abs(np.sum(a * b, axis=1))
    d /= (np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) + 1e-12)
    return 2 * np.arccos(np.clip(d, 0, 1))


def motion_mask(arm: np.ndarray, hand: Optional[np.ndarray], freq: float,
                pos_thr: float, rot_thr: float, hand_thr: float, half_window_s: float = 0.3) -> np.ndarray:
    """Per-frame 'moving' flag (length T). Speeds are measured over a centred window
    (+-half_window_s) so single-frame glove jitter does not count as motion."""
    T = len(arm)
    if T < 2:
        return np.zeros(T, bool)
    k = max(1, int(round(half_window_s * freq)))
    i = np.arange(T)
    lo, hi = np.maximum(i - k, 0), np.minimum(i + k, T - 1)
    span = (hi - lo) / freq
    pos_v = np.linalg.norm(arm[hi, :3] - arm[lo, :3], axis=1) / span
    rot_v = _quat_angles(arm[hi, 3:7], arm[lo, 3:7]) / span
    mv = (pos_v > pos_thr) | (rot_v > rot_thr)
    if hand is not None and len(hand) == T:
        mv |= np.linalg.norm(hand[hi] - hand[lo], axis=1) / span > hand_thr
    return mv


def _walk(h5: h5py.File) -> Dict[str, h5py.Dataset]:
    out = {}
    h5.visititems(lambda name, obj: out.__setitem__(name, obj) if isinstance(obj, h5py.Dataset) else None)
    return out


def trim_and_qc(src: Path, dst: Path, meta: dict, cfg: dict) -> dict:
    """Copy `src` to `dst` keeping only the active part (+ margins); return a QC report.

    cfg keys: lead_s, tail_s, still_pos_speed, still_rot_speed, still_hand_speed,
              min_duration_s, max_duration_s, max_step_m, max_track_err_m
    """
    rep: dict = {"file": str(dst), "errors": [], "warnings": [], **meta}
    with h5py.File(src, "r") as f:
        freq = float(f.attrs.get("sampling_frequency", 10.0))
        dsets = _walk(f)
        T = len(f["timestamps"]) if "timestamps" in f else None
        for k in (ARM_CMD, ARM_OBS, HAND_CMD, HAND_OBS):
            if k not in f:
                rep["errors"].append(f"missing {k}")
        imgs = [k for k in dsets if k.startswith(IMG_PREFIX) and k.endswith("/color")]
        if len(imgs) < 2:
            rep["errors"].append(f"expected 2 camera streams, found {imgs}")
        if rep["errors"] or T is None:
            rep["ok"] = False
            return rep

        arm_cmd = f[ARM_CMD][()]
        arm_obs = f[ARM_OBS][()]
        hand_cmd = f[HAND_CMD][()]
        mv = motion_mask(arm_cmd, hand_cmd, freq, cfg["still_pos_speed"],
                         cfg["still_rot_speed"], cfg["still_hand_speed"])
        if not mv.any():
            rep["errors"].append("no motion in episode")
            rep["ok"] = False
            return rep
        idx = np.flatnonzero(mv)
        start = max(0, int(idx[0] - round(cfg["lead_s"] * freq)))
        end = min(T, int(idx[-1] + round(cfg["tail_s"] * freq)) + 1)
        sl = slice(start, end)
        n = end - start
        dur = n / freq
        rep.update(frames=n, duration_s=round(dur, 2), trimmed=[start, end], raw_frames=T)

        # ---- checks on the kept part ----
        a, o, h = arm_cmd[sl], arm_obs[sl], hand_cmd[sl]
        for name, arr in (("arm_cmd", a), ("arm_obs", o), ("hand_cmd", h), ("hand_obs", f[HAND_OBS][sl])):
            if not np.isfinite(arr).all():
                rep["errors"].append(f"non-finite values in {name}")
        if a.shape[1] != 7 or o.shape[1] != 7:
            rep["errors"].append("arm pose is not 7-D")
        if h.shape[1] != 17:
            rep["errors"].append(f"hand command has {h.shape[1]} dims, expected 17")
        qn = np.linalg.norm(o[:, 3:], axis=1)
        if not np.allclose(qn, 1, atol=0.05):
            rep["errors"].append("invalid quaternion norms in arm observation")
        if dur < cfg["min_duration_s"]:
            rep["errors"].append(f"too short ({dur:.1f}s)")
        if dur > cfg["max_duration_s"]:
            rep["warnings"].append(f"long episode ({dur:.1f}s) - maybe two relocations or a struggle")
        step = np.linalg.norm(np.diff(a[:, :3], axis=0), axis=1)
        if step.size and step.max() > cfg["max_step_m"]:
            rep["warnings"].append(f"arm command jump {step.max()*100:.1f} cm in one step (glove glitch?)")
        err = np.linalg.norm(a[:, :3] - o[:, :3], axis=1)
        rep["track_err_mean_cm"] = round(float(err.mean() * 100), 2)
        if err.mean() > cfg["max_track_err_m"]:
            rep["warnings"].append(f"arm lags command by {err.mean()*100:.1f} cm on average")
        rep["hand_range_rad"] = round(float(np.ptp(h, axis=0).max()), 2)
        if rep["hand_range_rad"] < 0.3:
            rep["warnings"].append("hand barely moved - no grasp?")
        for k in imgs:
            v = f[k]
            probe = [int(i) for i in np.linspace(start, end - 1, min(6, n))]
            frames = np.stack([v[i].astype(np.int16) for i in probe])
            if frames.std() < 2:
                rep["errors"].append(f"{k} looks blank")
            elif len(probe) > 1 and np.abs(np.diff(frames, axis=0)).mean() < 0.5:
                rep["warnings"].append(f"{k} looks frozen")
        rep["ok"] = not rep["errors"]

        # ---- write trimmed copy ----
        tmp = dst.with_name("." + dst.name + ".part")
        with h5py.File(tmp, "w") as g:
            for k, v in f.attrs.items():
                g.attrs[k] = v
            for k, v in meta.items():
                g.attrs[k] = json.dumps(v) if isinstance(v, (dict, list)) else v
            g.attrs["trim_start"], g.attrs["trim_end"] = start, end
            for k, d in dsets.items():
                timeseries = d.shape and d.shape[0] == T and not any(s in k for s in STATIC_HINTS)
                data = d[sl] if timeseries else d[()]
                if k.startswith(IMG_PREFIX) and timeseries:
                    g.create_dataset(k, data=data, chunks=(1,) + data.shape[1:], compression="lzf")
                else:
                    g.create_dataset(k, data=data)
                for ak, av in d.attrs.items():
                    g[k].attrs[ak] = av
        tmp.replace(dst)
    return rep
