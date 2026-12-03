#!/usr/bin/env bash
# One command to start a recording session in tmux (3 panes):
#   0  record stack (cameras, ORCA hand, retargeter, Rokoko, arm teleop; upstream logger idle)
#   1  keyboard_runner for teleop PAUSE/RESUME only (Enter)
#   2  auto-recorder (keys: r/b/y colour, space pause, x abort, d discard last, q quit)
# Usage: scripts/start_session.sh <dataset_name> [red|blue|yellow|mixed] [operator]
# Prereqs (manual, see README): Franka unlocked + FCI on, controller running on the NUC,
# Rokoko calibrated + streaming, hand powered. Two people, one at the e-stop.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
DS="${1:?usage: start_session.sh <dataset_name> [colour] [operator]}"
COLOR="${2:-mixed}"; OP="${3:-}"
ENV="source '$REPO/scripts/env.sh'"
L="ros2 launch experiments record_demonstration.launch.py enable_keyboard_runner:=false storage_base_path:=/tmp/rwr_upstream_logger_unused"
K="ros2 run experiments keyboard_runner.py --right_hand --retargeter --teleop_pause_and_resume"
R="python3 '$REPO/autorec/recorder_node.py' --dataset '$DS' --color '$COLOR' --operator '$OP' --root \"\$DATA_ROOT\" --speak"
if ! command -v tmux >/dev/null; then
  echo "tmux not installed. Open 3 terminals and run in each (after: $ENV):"
  echo "  1) $L"; echo "  2) $K"; echo "  3) $R"; exit 0
fi
S="rec_$DS"
tmux new-session -d -s "$S" -n rec "bash -c \"$ENV; $L; exec bash\""
tmux split-window -t "$S" -v "bash -c \"$ENV; sleep 8; $K; exec bash\""
tmux split-window -t "$S" -h "bash -c \"$ENV; sleep 10; $R; exec bash\""
tmux select-layout -t "$S" main-horizontal
tmux select-pane -t "$S".2
echo "attach with: tmux attach -t $S   (Ctrl-b + arrow to switch panes; teleop Enter goes to pane 1)"
tmux attach -t "$S"
