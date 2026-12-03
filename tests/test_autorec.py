"""Offline tests (no ROS): python -m pytest -q tests"""
import json
import subprocess
import sys
from pathlib import Path

import h5py
import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from autorec.core import Segmenter, Thresholds  # noqa: E402
from autorec.qc import trim_and_qc  # noqa: E402

CFG = yaml.safe_load((REPO / "config" / "autorec.yaml").read_text())
HOME = np.array([0.5, 0.0, 0.3])
Q0 = np.array([1.0, 0, 0, 0])


def synth(plan, hz=60.0, noise=0.0005, seed=0):
    """plan: list of ("rest", seconds) / ("move", seconds). Moves go out to a target and back."""
    rng = np.random.default_rng(seed)
    t, arm, hand = [], [], []
    now = 0.0
    for kind, dur in plan:
        n = int(dur * hz)
        for i in range(n):
            if kind == "rest":
                p, g = HOME.copy(), 0.0
            else:
                ph = np.sin(np.pi * i / n)                 # out and back
                p = HOME + ph * np.array([0.15, 0.2, -0.15])
                g = 1.2 * np.sin(np.pi * i / n) ** 2      # close and open the hand
            t.append(now)
            arm.append(np.concatenate([p + rng.normal(0, noise, 3), Q0]))
            hand.append(np.full(17, g) + rng.normal(0, 0.002, 17))
            now += 1 / hz
    return np.array(t), np.array(arm), np.array(hand)


def run(t, arm, hand, th):
    seg = Segmenter(th)
    events = []
    for i in range(len(t)):
        seg.add_arm(t[i], arm[i])
        seg.add_hand(t[i], hand[i])
        for a in seg.tick(t[i]):
            events.append((round(t[i], 2), a.kind, a.reason))
    return seg, events


def test_three_relocations_give_three_episodes():
    th = Thresholds.from_dict(CFG["thresholds"])
    plan = [("rest", 3)] + [("move", 6), ("rest", 3)] * 3
    _, ev = run(*synth(plan), th)
    saves = [e for e in ev if e[1] == "save"]
    assert len(saves) == 3, ev
    assert ev[0][1] == "open"


def test_twitch_is_not_an_episode():
    th = Thresholds.from_dict(CFG["thresholds"])
    _, ev = run(*synth([("rest", 3), ("move", 1.0), ("rest", 3)]), th)
    assert not [e for e in ev if e[1] == "save"], ev


def test_short_pause_mid_task_does_not_split():
    th = Thresholds.from_dict(CFG["thresholds"])
    # 0.6 s stop in the middle of a relocation is shorter than rest_end_s
    plan = [("rest", 3), ("move", 4), ("rest", 0.6), ("move", 4), ("rest", 3)]
    _, ev = run(*synth(plan), th)
    assert len([e for e in ev if e[1] == "save"]) == 1, ev


def test_home_radius_blocks_split_away_from_home():
    d = dict(CFG["thresholds"], home_radius=0.05)
    th = Thresholds.from_dict(d)
    t, arm, hand = synth([("rest", 2), ("move", 3), ("rest", 2), ("move", 3), ("rest", 3)])
    # make the middle rest happen away from home: shift samples between 5 s and 7 s
    mid = (t >= 5) & (t < 7)
    arm[mid, :3] += np.array([0.2, 0, 0])
    seg = Segmenter(th)
    saves = 0
    for i in range(len(t)):
        seg.add_arm(t[i], arm[i]); seg.add_hand(t[i], hand[i])
        if i == 10:
            seg.set_home()
        saves += sum(a.kind == "save" for a in seg.tick(t[i]))
    assert saves == 1


def test_teleop_stop_discards_and_long_rest_rotates():
    th = Thresholds.from_dict(CFG["thresholds"])
    t, arm, hand = synth([("rest", 20)])
    seg, ev = run(t, arm, hand, th)
    assert any(e[2] == "long rest, rotating bag" for e in ev)
    acts = seg.tick(t[-1] + 2.0)            # no new commands -> stale
    assert [a.kind for a in acts] == ["discard"] and seg.state == "IDLE"


def write_synced(path, t, arm, hand, hz=10):
    """Synthetic file in the layout produced by upstream syncronize_data.py."""
    T = len(t)
    with h5py.File(path, "w") as f:
        f.attrs["sampling_frequency"] = hz
        f["timestamps"] = (t * 1e9).astype(np.int64) + 1_700_000_000_000_000_000
        f["right/actions_arm"] = arm
        f["observations/right/qpos_arm"] = arm + 0.002
        f["right/actions_hand"] = hand
        f["observations/right/qpos_hand"] = hand * 0.9
        rng = np.random.default_rng(1)
        for cam in ("oakd_front_view", "oakd_wrist_view"):
            f[f"observations/images/{cam}/color"] = rng.integers(0, 255, (T, 27, 48, 3), dtype=np.uint8)
            f[f"observations/images/{cam}/intrinsics"] = np.eye(3)


def test_trim_and_qc(tmp_path):
    t, arm, hand = synth([("rest", 3), ("move", 6), ("rest", 3)], hz=10)
    src = tmp_path / "s.h5"
    write_synced(src, t, arm, hand)
    rep = trim_and_qc(src, tmp_path / "out.h5", {"color": "red"}, CFG["qc"])
    assert rep["ok"], rep
    assert rep["frames"] < len(t) and 5.5 <= rep["duration_s"] <= 7.5
    with h5py.File(tmp_path / "out.h5") as f:
        n = rep["frames"]
        assert len(f["timestamps"]) == n
        assert f["observations/images/oakd_front_view/color"].shape[0] == n
        assert f["observations/images/oakd_front_view/intrinsics"].shape == (3, 3)
        assert f.attrs["color"] == "red"


def test_qc_rejects_no_motion(tmp_path):
    t, arm, hand = synth([("rest", 5)], hz=10)
    write_synced(tmp_path / "s.h5", t, arm, hand)
    rep = trim_and_qc(tmp_path / "s.h5", tmp_path / "o.h5", {}, CFG["qc"])
    assert not rep["ok"]


def test_split_offline_cli(tmp_path):
    t, arm, hand = synth([("rest", 3)] + [("move", 6), ("rest", 3)] * 4, hz=10)
    src = tmp_path / "long"
    src.mkdir()
    write_synced(src / "0000.h5", t, arm, hand)
    out = tmp_path / "eps"
    r = subprocess.run([sys.executable, str(REPO / "scripts" / "split_offline.py"), str(src),
                        "--out", str(out), "--color", "blue"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    eps = sorted(out.glob("*.h5"))
    assert len(eps) == 4, r.stdout
    reps = [json.loads(l) for l in (out / "episodes.jsonl").open()]
    assert all(x["status"] == "ok" for x in reps)
