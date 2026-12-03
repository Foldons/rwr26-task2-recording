#!/usr/bin/env bash
# Source me:  source scripts/env.sh   -> ROS Humble workspace + Task 2 env vars + this repo on PYTHONPATH
_AR_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -f "$_AR_REPO/config/station.env" ] && source "$_AR_REPO/config/station.env" \
  || source "$_AR_REPO/config/station.env.example"
if [ -n "${RWR_ACTIVATE:-}" ]; then
  eval "$RWR_ACTIVATE"
elif command -v pixi >/dev/null && [ -f "$RWR_WS/pixi.toml" ]; then
  eval "$(cd "$RWR_WS" && pixi shell-hook)"
fi
[ -f "$RWR_WS/install/setup.bash" ] && source "$RWR_WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export PYTHONPATH="$_AR_REPO${PYTHONPATH:+:$PYTHONPATH}"
export AUTOREC_REPO="$_AR_REPO" DATA_ROOT="${DATA_ROOT:-$HOME/rwr26_data}"
command -v ros2 >/dev/null || echo "!! ros2 not found - set RWR_WS / RWR_ACTIVATE in config/station.env"
