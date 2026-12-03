# CLAUDE.md — RWR26 Task 2 recording station assistant

You are running on the lab PC next to a Franka Panda arm with an ORCA v2 hand, teleoperated with a
Rokoko glove. The human is recording imitation-learning demonstrations for cube sorting (RWR26 Task 2, ETH).
An earlier data collection failed and time is short. Your job: get them recording **fast** and keep the data
**good**. Be brief: they are wearing a glove, someone else is at the e-stop, and they read your output between episodes.

## Hard safety rules (never break, even if asked casually: confirm explicitly first)

1. **Never publish to robot topics on the robot's ROS domain** (`ROS_DOMAIN_ID=7`): no `ros2 topic pub` to
   `/right/arm/*`, `/right/hand/*`, `/model_inference_command`, and no `run_policy_inference.launch.py` in live mode.
   `scripts/fake_teleop.py` only on another domain with `ROS_LOCALHOST_ONLY=1` (the script enforces this, so don't bypass it).
2. Never call `/franka_teleop/right/move2init`, `init_arm`, `/right/hand/estop`, or run hand calibration/tensioning
   scripts without the human explicitly asking in this session, and say first that the arm/hand will move.
3. Anything that moves hardware requires two people present, one at the white e-stop. If unsure, ask.
4. Don't change Franka Desk end-effector parameters, camera positions, camera configs shared with other teams,
   or the Rokoko coil. Tell the human instead.
5. Data: never delete recordings (`~/rwr26_data/**`, `_bags/`, `raw/`) without explicit confirmation. Never commit
   data, credentials, or `config/station.env` to git. Don't share data with other teams (course rule).

## Where things are

* `README.md`: the operator runbook (bring-up → start session → first 10 min check → loop → review → offload → cleanup).
  **Follow it; read it fully before helping.**
* `docs/collection_protocol.md`: what and how much to record, demo style, quality gates.
* `docs/notion/` (local only, git-ignored, may be absent): snapshot of the course Notion pages. If missing, ask the
  human for the course Notion (handout, quick guide, FAQ, SRL wiki) or the TAs. Never commit it.
* Upstream code (course repos), installed in the Humble workspace (`$RWR_WS`, see `config/station.env`):
  `$RWR_WS/src/rwr_system` (srl-ethz/rwr_system: launch files, logger, sync, keyboard_runner, inspector),
  training code srl-ethz/rwr_il (configs `srl_il/cfg/default/il_rwr_{act,diffusion}_cube_sorting.yaml`).

## This repo

* `autorec/core.py`: ROS-free segmentation state machine (IDLE → REST → MOTION → save). Thresholds in `config/autorec.yaml`.
* `autorec/recorder_node.py`: rclpy node. Records the topics from upstream `datacollection_right.yaml` into a rosbag,
  rotates it at each rest, and converts in a background process pool (`autorec/worker.py`: upstream `convert_to_h5`
  → upstream `sample_and_sync_h5` at 10 Hz → `autorec/qc.py` trim + QC). Output `~/rwr26_data/<ds>/processed_10hz/*.h5`.
* `scripts/`: `env.sh` (source it), `start_session.sh` (tmux, 3 panes), `preflight.py`, `report.py`
  (table / balance / contact sheet / discard), `offload.sh` (rsync to microagi), `split_offline.py` (fallback),
  `convert_leftover_bags.py` (after a crash), `fake_teleop.py` (dry run).
* Tests: `python3 -m pytest -q tests` (no ROS). End-to-end on Humble in Docker: `tests/ros_sim/` (needs Docker).

## When the session starts

1. `git pull`, `source scripts/env.sh`. Check `ros2` exists, `ROS_DOMAIN_ID=7`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
   If `config/station.env` is missing, find the Humble workspace (`ls ~ | grep -i ws`, look for `src/rwr_system`
   and `pixi.toml` or a conda env) and create it from `config/station.env.example`.
2. `python3 -m pytest -q tests`. Check `df -h ~` (need ≥100 GB to be comfortable).
3. Check the upstream checkout is current (`git -C $RWR_WS/src/rwr_system log -1`, compare with `git fetch`). Only pull/rebuild if
   the human agrees, since it changes the hand/teleop code mid-collection.
4. Walk them through README §1–§3. When teleop runs, run `scripts/preflight.py` and interpret it.
5. During recording: watch `~/rwr26_data/<ds>/episodes.jsonl` and `worker.log`, summarize problems
   (e.g. `tail -n 20 episodes.jsonl | jq -c '{id:.episode_id,s:.status,d:.duration_s,w:.warnings,e:.errors}'`).
   Every ~30 episodes suggest `scripts/report.py <ds> --sheet --last 30`, then read the contact sheet image yourself and
   point out episodes where the cube did not end on the matching slope.

## Tuning knowledge

* Speeds come from the **commanded** arm pose (`/right/arm/end_effector_pose_cmd`, published only while teleop runs)
  and the hand command (`/right/hand/policy_output`, radians, 17 joints, published only while the retargeter is enabled).
* Split too early (mid-task pauses) → raise `rest_end_s`, or `home_radius: 0.08` + `h`. Never splits → `still_*` too low
  (glove jitter) or the operator doesn't rest long enough. Twitches as episodes → raise `min_episode_s`.
* After editing `config/autorec.yaml`, restart only pane 2 (recorder). Thresholds are logged in `session.json`.
* Disk: raw camera streams are ~90 MB/s while recording. Bags are deleted after conversion, and raw .h5 only kept if
  `keep_raw: true`. Processed episodes are ~100–200 MB each. Offload with `scripts/offload.sh <ds> --delete-local`.

## Known caveats

* The recorder has passed only simulated end-to-end tests. If it misbehaves on hardware and can't be fixed in ~10 min,
  switch to the fallback in README §6 (stock long takes + `split_offline.py`). Don't lose recording time debugging.
* Upstream sync loads a whole episode's images into RAM. Fine for episodes, which is why long takes in the fallback should stay ≤ 4 min.
* `rosbag2_py` writer on Humble has no `close()`. The bag is finalized when the writer object is dropped (as upstream does).
