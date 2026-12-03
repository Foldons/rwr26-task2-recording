"""ROS-free episode segmentation for continuous teleoperated recording.

The operator works continuously: rest -> pick -> place -> return -> rest -> ...
This module turns the stream of commanded arm poses and hand commands into
episode boundaries. It knows nothing about ROS or rosbags: the caller feeds it
samples and a clock and receives back actions ("open", "save", "discard").

The same code runs online (autorec/recorder_node.py) and offline
(scripts/split_offline.py), so thresholds tuned on one carry over to the other.
"""
from __future__ import annotations

import collections
import math
from dataclasses import dataclass, field, fields
from typing import Deque, List, Optional, Tuple

import numpy as np


@dataclass
class Thresholds:
    # Speeds are estimated over this window (seconds) to suppress glove jitter.
    window_s: float = 0.25
    # "moving" if ANY of these is exceeded (m/s, rad/s, rad/s joint-space norm)
    move_pos_speed: float = 0.05
    move_rot_speed: float = 0.6
    move_hand_speed: float = 1.5
    # "still" only if ALL are below these
    still_pos_speed: float = 0.015
    still_rot_speed: float = 0.25
    still_hand_speed: float = 0.5
    # moving must persist this long before an episode starts (filters twitches)
    move_confirm_s: float = 0.2
    # still for this long ends the episode
    rest_end_s: float = 1.2
    # episodes whose motion part is shorter than this are treated as twitches
    min_episode_s: float = 3.0
    # warn (beep) if a single episode runs longer than this
    max_episode_s: float = 60.0
    # while resting, the open bag is restarted after this long so long breaks
    # do not produce huge files. The kept pre-roll is trimmed later anyway.
    preroll_max_s: float = 6.0
    # if > 0 and a home pose is set, an episode only ends when still AND within
    # this distance (m) of home. Prevents splitting on a mid-task pause.
    home_radius: float = 0.0
    # commanded pose older than this = teleop paused/inactive
    stale_s: float = 0.5

    @classmethod
    def from_dict(cls, d: dict) -> "Thresholds":
        names = {f.name for f in fields(cls)}
        unknown = set(d) - names
        if unknown:
            raise ValueError(f"Unknown threshold keys: {sorted(unknown)}")
        return cls(**d)


def quat_angle(q1: np.ndarray, q2: np.ndarray) -> float:
    """Rotation angle (rad) between two unit quaternions (x, y, z, w)."""
    d = abs(float(np.dot(q1, q2)) / (np.linalg.norm(q1) * np.linalg.norm(q2) + 1e-12))
    return 2.0 * math.acos(min(1.0, d))


class MotionEstimator:
    """Windowed speeds of the commanded arm pose and hand command."""

    def __init__(self, window_s: float):
        self.window_s = window_s
        self.arm: Deque[Tuple[float, np.ndarray]] = collections.deque()
        self.hand: Deque[Tuple[float, np.ndarray]] = collections.deque()

    def add_arm(self, t: float, pose7) -> None:
        self.arm.append((t, np.asarray(pose7, dtype=float)))
        self._prune(self.arm, t)

    def add_hand(self, t: float, q) -> None:
        self.hand.append((t, np.asarray(q, dtype=float)))
        self._prune(self.hand, t)

    def _prune(self, buf, t):
        # keep one sample older than the window so we can always span it
        while len(buf) > 2 and buf[1][0] < t - self.window_s:
            buf.popleft()

    @staticmethod
    def _span(buf):
        if len(buf) < 2:
            return None
        (t0, a), (t1, b) = buf[0], buf[-1]
        dt = t1 - t0
        return (a, b, dt) if dt > 1e-3 else None

    def last_arm_time(self) -> Optional[float]:
        return self.arm[-1][0] if self.arm else None

    def last_pos(self) -> Optional[np.ndarray]:
        return self.arm[-1][1][:3].copy() if self.arm else None

    def last_pose(self) -> Optional[np.ndarray]:
        return self.arm[-1][1].copy() if self.arm else None

    def speeds(self) -> Tuple[float, float, float]:
        """(pos m/s, rot rad/s, hand rad/s). Missing streams count as 0."""
        pos = rot = hand = 0.0
        s = self._span(self.arm)
        if s:
            a, b, dt = s
            pos = float(np.linalg.norm(b[:3] - a[:3]) / dt)
            rot = quat_angle(a[3:7], b[3:7]) / dt
        s = self._span(self.hand)
        if s:
            a, b, dt = s
            if a.shape == b.shape:
                hand = float(np.linalg.norm(b - a) / dt)
        return pos, rot, hand


@dataclass
class Action:
    kind: str            # "open" | "save" | "discard" | "warn"
    reason: str = ""
    motion_start: Optional[float] = None
    motion_end: Optional[float] = None


class Segmenter:
    """State machine: IDLE -> REST -> MOTION -> (save) -> REST ...

    IDLE   : teleop inactive (no fresh commands) or paused by the user. No bag.
    REST   : bag open, operator still. Becomes MOTION after confirmed motion.
    MOTION : episode in progress. Ends after `rest_end_s` of stillness.
    """

    def __init__(self, th: Thresholds, save_on_teleop_stop: bool = False):
        self.th = th
        self.est = MotionEstimator(th.window_s)
        self.save_on_teleop_stop = save_on_teleop_stop
        self.state = "IDLE"
        self.user_paused = False
        self.home: Optional[np.ndarray] = None
        self.bag_start = 0.0
        self.moving_since: Optional[float] = None
        self.still_since: Optional[float] = None
        self.motion_start: Optional[float] = None
        self.warned_long = False
        self.last_speeds = (0.0, 0.0, 0.0)

    # ---- inputs -------------------------------------------------------
    def add_arm(self, t, pose7):
        self.est.add_arm(t, pose7)

    def add_hand(self, t, q):
        self.est.add_hand(t, q)

    def set_home(self) -> Optional[np.ndarray]:
        self.home = self.est.last_pos()
        return self.home

    def clear_home(self):
        self.home = None

    # ---- user commands ------------------------------------------------
    def cmd_pause(self, now) -> List[Action]:
        self.user_paused = True
        if self.state == "IDLE":
            return []
        self.state = "IDLE"
        return [Action("discard", "paused by user")]

    def cmd_resume(self, now) -> List[Action]:
        self.user_paused = False
        return []

    def cmd_abort(self, now) -> List[Action]:
        """Throw away the current (bad) attempt and start fresh."""
        if self.state == "IDLE":
            return []
        self._enter_rest(now)
        return [Action("discard", "aborted by user"), Action("open")]

    def cmd_split(self, now) -> List[Action]:
        """Force-save the current episode now."""
        if self.state != "MOTION":
            return []
        acts = [Action("save", "forced split", self.motion_start, now), Action("open")]
        self._enter_rest(now)
        return acts

    # ---- clock ----------------------------------------------------------
    def _enter_rest(self, now):
        self.state = "REST"
        self.bag_start = now
        self.moving_since = None
        self.still_since = now
        self.motion_start = None
        self.warned_long = False

    def teleop_active(self, now) -> bool:
        t = self.est.last_arm_time()
        return t is not None and (now - t) < self.th.stale_s

    def _near_home(self) -> bool:
        if self.home is None or self.th.home_radius <= 0:
            return True
        p = self.est.last_pos()
        return p is not None and float(np.linalg.norm(p - self.home)) < self.th.home_radius

    def tick(self, now: float) -> List[Action]:
        th = self.th
        acts: List[Action] = []
        active = self.teleop_active(now) and not self.user_paused

        if not active:
            if self.state == "MOTION" and self.save_on_teleop_stop and \
                    (now - self.motion_start) >= th.min_episode_s:
                acts.append(Action("save", "teleop stopped", self.motion_start, now))
            elif self.state != "IDLE":
                acts.append(Action("discard", "teleop inactive"))
            self.state = "IDLE"
            return acts

        if self.state == "IDLE":
            self._enter_rest(now)
            return [Action("open")]

        pos, rot, hand = self.est.speeds()
        self.last_speeds = (pos, rot, hand)
        moving = pos > th.move_pos_speed or rot > th.move_rot_speed or hand > th.move_hand_speed
        still = pos < th.still_pos_speed and rot < th.still_rot_speed and hand < th.still_hand_speed

        if moving:
            self.still_since = None
            if self.moving_since is None:
                self.moving_since = now
        else:
            self.moving_since = None
            if still and self.still_since is None:
                self.still_since = now
            elif not still:
                self.still_since = None

        if self.state == "REST":
            if self.moving_since is not None and now - self.moving_since >= th.move_confirm_s:
                self.state = "MOTION"
                # the window delays detection; start the episode at the window start
                self.motion_start = self.moving_since - th.window_s
                self.warned_long = False
            elif self.still_since is not None and now - self.bag_start > th.preroll_max_s \
                    and now - self.still_since > th.preroll_max_s / 2:
                # long break: restart the bag so it does not grow
                acts += [Action("discard", "long rest, rotating bag"), Action("open")]
                self.bag_start = now
        elif self.state == "MOTION":
            if self.still_since is not None and now - self.still_since >= th.rest_end_s \
                    and self._near_home():
                motion_end = self.still_since
                if motion_end - self.motion_start >= th.min_episode_s:
                    acts += [Action("save", "rest detected", self.motion_start, motion_end),
                             Action("open")]
                    self._enter_rest(now)
                else:
                    # twitch: go back to resting in the same bag
                    self.state = "REST"
                    self.motion_start = None
            elif not self.warned_long and now - self.motion_start > th.max_episode_s:
                self.warned_long = True
                acts.append(Action("warn", f"episode longer than {th.max_episode_s:.0f}s"))
        return acts
