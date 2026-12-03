# RWR26 Task 2 – hands-free demonstration recording

Record cube-sorting demonstrations **continuously**: wear the glove and keep working.
Rest still for about 1.5 s at a home pose, then pick, place and return, then rest again.
Each relocation is saved automatically as one episode. In the background it is
converted, synchronized to 10 Hz, trimmed and quality-checked. You get an audio
beep or voice per saved episode, so you never have to touch the keyboard.

The output is exactly the format the course pipeline expects: the upstream `bag2h5_converter` and
`syncronize_data.py` are reused unchanged, and `rwr_il`'s `faive_dataset_zarr` loader reads the result.

| Status | |
|---|---|
| Segmentation, trimming, QC, offline split | unit tests (`tests/test_autorec.py`) |
| Full recorder on ROS 2 Humble with the upstream converter/sync | end-to-end sim test in Docker (`tests/ros_sim/`): 4 simulated relocations → 4 episodes |
| On the real station | **not yet run**. Do the 10-minute check in step 3 first |

Background reading: the course Notion (handout, quick guide, FAQ, SRL wiki pages). A local snapshot can live in `docs/notion/` (git-ignored, not published).
Data-collection strategy is in [`docs/collection_protocol.md`](docs/collection_protocol.md).

---

## 0. Once, on the lab PC

Prerequisite: `rwr_system` is installed per its README section **"Installation for Task 2"**
(ROS 2 Humble workspace, e.g. `~/rwr_humble_ws`). This repo only adds tools on top.

```bash
git clone <this repo> ~/rwr26-task2-recording && cd ~/rwr26-task2-recording
cp config/station.env.example config/station.env   # set RWR_WS, DATA_ROOT, OFFLOAD_DEST
source scripts/env.sh                                 # pixi/conda + ROS + PYTHONPATH
python3 -m pytest -q tests                            # 8 passed (needs h5py, scipy, pyyaml)
sudo apt install tmux speech-dispatcher               # optional: 3-pane session + spoken feedback
```

Dry run without hardware (about 1 min). It uses a separate, localhost-only ROS domain and
refuses to run on domain 7:
```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
python3 autorec/recorder_node.py --dataset dryrun --root /tmp/autorec_dry --speak &
python3 scripts/fake_teleop.py --cycles 3; kill -INT %1
python3 scripts/report.py /tmp/autorec_dry/dryrun          # expect 3 episodes
```

## 1. Station bring-up (quick guide, two people, one always at the e-stop)

1. Ethernet from the switch; USB: both OAK-D cameras + ORCA hand.
2. Franka Desk (Chrome, `172.16.0.<4|6>`): release e-stop → unlock brakes → activate FCI.
   Check the end-effector parameters match the current values (photo on the SRL wiki page "ORCA hand mount").
3. NUC controller: `ssh paco` (or `panda@172.16.0.254`) → `cd multipanda_ros2 && ./run` →
   `source ~/multipanda_ws/install/setup.bash` →
   `ros2 launch franka_bringup multimode_franka.launch.py robot_ip_1:=<FRANKA_IP>`.
4. Rokoko laptop: gloves (BOTH, even for right-hand only) and coil on → calibrate → streaming
   destination = this PC's `hostname -I` (first address), port 14043 → **ACTIVATE**.
5. Cameras: MXIDs in `rwr_system/experiments/cfgs/cams/cube_sorting_task.yaml` must match
   (`python3 .../ingress/oakd/oakd_ingress.py --no-depth --visualize`). **Never move the cameras.**

## 2. Start a session

```bash
cd ~/rwr26-task2-recording && git pull
scripts/start_session.sh red_s1 red <operator>      # dataset name, colour label, operator name
```
This opens tmux with three panes:
* **pane 0**: record stack (`record_demonstration.launch.py enable_keyboard_runner:=false`). The hand moves during init.
* **pane 1**: `keyboard_runner` used only for **teleop pause/resume**: Enter = start teleop, Enter = pause.
* **pane 2**: the auto-recorder (status line + keys).

No tmux? The script prints the three commands to run in separate terminals.
Then run `python3 scripts/preflight.py` in a 4th terminal while teleop is running. It checks topic rates,
the Franka controller links, `ROS_DOMAIN_ID=7`, cyclonedds and free disk space.

Recorder keys (pane 2; the e-stop person can press them):

| key | action |
|---|---|
| `r` `b` `y` `m` | colour label for the next episodes (red/blue/yellow/mixed) |
| `space` | pause/resume auto-recording (teleop keeps running) |
| `x` | abort the current attempt (fumbled grasp etc.) |
| `d` | discard the **last saved** episode (e.g. cube fell off the slope) |
| `s` | save the current episode now |
| `h` / `H` | set / clear home pose (also stored in `session.json`, reuse as `arm_init_pose` for inference) |
| `v` | live speeds vs thresholds (for tuning) |
| `q` | quit. Waits for running conversions |

## 3. First 10 minutes at the station (do not skip)

1. Start teleop (pane 1, Enter), press `v` in pane 2. **Hold still**: `v`, `w` and `hand` must sit
   clearly below the first number in brackets (the still threshold). Glove jitter is usually around 0.3–0.8 cm/s.
   **Move slowly** as you would while aligning a grasp: the speeds should exceed the second number.
   If they don't, edit `config/autorec.yaml` → `thresholds` and restart pane 2.
2. Record 3 relocations. Each should give one beep and one `OK ... 9.8s` line.
3. Run `python3 scripts/report.py ~/rwr26_data/red_s1 --sheet` and open `contact_sheet.jpg`.
   Also inspect one file the official way: `python3 $RWR_WS/src/rwr_system/experiments/scripts/inspect_demonstration.py <file> --output /tmp/prev`.
4. Optional: set `home_radius: 0.08` and press `h` at your rest pose. Episodes then only split when you rest
   near home, which makes splits robust to mid-task pauses.

## 4. Recording loop

```
rest at home ≥1.5 s ─► reach ─► grasp ─► place on the slope of the same colour ─► return home ─► rest ≥1.5 s ─► ...
                       └──────────────── one episode (auto-saved) ────────────────┘
```
* The cube slides back into the arena by itself, so no reset is needed. Leading and trailing rest is trimmed automatically.
* A pause shorter than about 1.2 s mid-task does not split the episode. A tiny twitch at rest (<3 s of motion) is ignored.
* Mistakes: press `x` while it happens or `d` right after the beep. A failed episode is worse than no episode.
* The status line shows `ok / rej / disc / queue / free GB`. If `queue` keeps growing, conversion
  can't keep up, so take a short break. Below `min_free_gb` the recorder pauses itself.
* Pausing teleop (pane 1) mid-episode discards that attempt.

## 5. Review, curate, offload

```bash
python3 scripts/report.py ~/rwr26_data/red_s1 --sheet --last 30   # table, colour balance, contact sheet
python3 scripts/report.py ~/rwr26_data/red_s1 --discard <episode_id> ...
scripts/offload.sh ~/rwr26_data/red_s1                     # rsync processed data to microagi
scripts/offload.sh ~/rwr26_data/red_s1 --delete-local      # ... and free the lab disk after checksum verification
```
Offload target: `OFFLOAD_DEST` in `config/station.env`. The default is `microagi:~/rwr26_data/`, which needs this in
`~/.ssh/config` on the lab PC: `Host microagi / HostName <microagi IP> / User <your user>`.
microagi sits on a private network, so you will likely need the VPN. You also need a key on the lab PC:
`ssh-keygen -t ed25519` → `ssh-copy-id microagi` (or ask the owner to add the public key). If the lab PC can't reach it, copy the data to a USB SSD
(`rsync -a ~/rwr26_data/<ds>/processed_10hz /media/...`) or to the course training server.
The data is team-private: the handout forbids sharing data across teams.

Layout per dataset (`~/rwr26_data/<dataset>/`):
```
processed_10hz/            <- training data: export RWR_IL_DATA_DIR=<this folder> (or a parent with merged sets)
processed_10hz_rejected/   QC failures (kept for inspection)
processed_10hz_discarded/  your x/d discards
episodes.jsonl             one QC report per episode (duration, warnings, colour, trim range)
session.json               thresholds, home pose, operator, repo commit
worker.log                 conversion log;   _bags/ temporary (should be empty when idle)
```
Training (on microagi): `cd rwr_il && export PYTHONPATH=$PWD RWR_IL_DATA_DIR=<processed_10hz> RWR_IL_CACHE_DIR=<cache>`
→ `python3 scripts/run_pipeline.py --config-name=il_rwr_act_cube_sorting` (or `..._diffusion_...`). Set
`dataset_name` (the zarr cache name) per data mix, or use `overwrite: true` when files change.

## 6. If something breaks

| symptom | fix |
|---|---|
| status stays `IDLE (teleop off)` | teleop not running (pane 1 Enter), or `/right/arm/end_effector_pose_cmd` not published, or wrong ROS domain |
| never leaves `REST` while moving | thresholds too high: press `v` and lower `move_*` |
| episodes split mid-task | raise `rest_end_s` (e.g. 1.8) or use `home_radius` + `h` |
| all episodes `REJECTED` | read `worker.log` and the error in `episodes.jsonl` (missing camera? hand topic?) |
| recorder crashed | restart it. Then `python3 scripts/convert_leftover_bags.py ~/rwr26_data/<ds>` (a bag without `metadata.yaml`: `ros2 bag reindex <bag>` first) |
| auto-recorder unusable | **fallback**: stock recording of long takes (`ros2 launch experiments record_demonstration.launch.py storage_base_path:=$DATA_ROOT dataset_name:=<ds>_long`, Enter = start, work continuously for 2–4 min, Enter = stop, save), then `ros2 run logger syncronize_data.py <dir> --sampling_freq 10 --cfg_file .../datacollection_right.yaml` and `python3 scripts/split_offline.py <dir>_processed_10hz --out $DATA_ROOT/<ds>/processed_10hz --color red` |
| Rokoko stuck at "move your hands" | stop calibration, power-cycle the coil (only if no other team uses it), retry |
| arm jitters/shakes | stop, check Franka Desk end-effector params, ask the TAs |

## 7. Before leaving

Offload data → Rokoko Studio closed, laptop shut down, gloves unplugged (they heat up), power bank charging,
coil off → Franka Desk: deactivate FCI, lock the brakes (yellow light) → log out of the PC, unplug USB.
