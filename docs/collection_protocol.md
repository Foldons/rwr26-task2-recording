# Data collection protocol (what to record, how much, in which order)

Grading recap (handout §2): per subtask, the number of successful relocations in **3 minutes**, taken as the
median of 3 runs. The policy runs fully autonomously. The arena is **slightly moved/rotated** at evaluation
(never by something like 180°). Subtask 1 uses one colour of your choice and the cube is not changed during a run. Subtask 2 uses
red/blue/yellow, one cube at a time, the colour is changed randomly between runs, and it must be the **same policy**.

## Plan

| block | dataset name | colour | target (usable) | purpose |
|---|---|---|---|---|
| A | `red_s1` | the colour you pick for subtask 1 (red is assumed here) | 120–150 | subtask 1. Start training after ~100 |
| B | `blue_s2` | blue | 100–120 | subtask 2 |
| C | `yellow_s2` | yellow | 100–120 | subtask 2 |
| D | top-up | whichever is lowest / weakest in tests | +30 each | balance + failure cases seen in rollouts |

* Subtask 2 trains on A+B+C. Keep the colours **balanced** (handout). `scripts/report.py` warns at >30% imbalance.
* One colour per dataset folder makes balancing and ablations trivial. Merge by pointing `RWR_IL_DATA_DIR` to a
  folder of symlinks, or copy the files together.
* Throughput: about 10–15 s per relocation, so roughly 150–200 per hour of glove time in theory and about 100 per hour realistically.
  Swap the operator every 30–40 min (fatigue makes demonstrations sloppy). Re-check the Rokoko calibration when switching.
* Offload and kick off a first training run on microagi after block A's first ~100. Test it on the robot
  while recording continues, so you learn early what is missing.

## How to demonstrate (consistency beats cleverness)

1. **Same home pose** every time: hovering above the arena, hand open, both cameras seeing the arena.
   Set it with `h` (stored in `session.json`) and use the same pose as `arm_init_pose` for inference.
2. **One strategy**: same approach direction, same grasp type, same placement point on the slope. Multimodal
   demonstrations (sometimes from the left, sometimes from the right) hurt ACT and Diffusion with little data.
3. **Brisk but smooth**: the policy copies your speed, and the score counts relocations per 3 min. Don't
   hesitate mid-air: hesitation becomes policy hesitation.
4. **Cover the start distribution**: cube anywhere in the arena where it can come to rest, in all yaw angles.
   Wherever the cube lands after sliding back is natural randomization. When it keeps landing in the
   same spot, the e-stop person nudges it (while you rest, before you move).
5. **Arena perturbation**: every ~25 episodes shift the arena by a few cm and/or rotate it by up to ~10°, and note it in
   `--notes` / the session log. Never move the cameras, which are shared with other teams.
6. **Recoveries, a few on purpose (~10%)**: a slipped grasp followed by a successful regrasp is valuable. A dropped cube that
   ends outside the arena, or a wrong slope, gets discarded (`d`).
7. **Wrist camera**: keep the cube visible in the wrist view during the approach (don't occlude it with the thumb).

## Quality gates (automatic + human)

Automatic per episode (`episodes.jsonl`): all streams present, 17-D hand, valid quaternions, duration 2.5–45 s,
no command jumps >5 cm/0.1 s (glove glitch), arm tracking error <4 cm, images not blank/frozen, hand moved (grasp).
Warnings don't reject, but review them.

Human, every ~30 episodes: `python3 scripts/report.py <ds> --sheet --last 30`, then look at the end frames. Did the
cube end on the correct slope? Discard otherwise.

## Session log template (copy into your notes)

```
date / station / Franka IP / EE params screenshot taken? / operator / glove pair
dataset, colour, arena pose changes (episode id → shift), thresholds changed?, issues
```
