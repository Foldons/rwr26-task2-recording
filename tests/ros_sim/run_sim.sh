#!/usr/bin/env bash
# Inside the container: fake teleop (4 relocations) -> recorder -> check 4 OK episodes.
set -eo pipefail
source /opt/ros/humble/setup.bash; source /ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PYTHONPATH=/autorec:$PYTHONPATH
CFG=/ws/src/rwr_system/experiments/cfgs/logger/datacollection_right.yaml
OUT=/tmp/autorec_sim
cd /autorec && python3 -m pytest -q tests
mkfifo /tmp/keys; exec 3<>/tmp/keys
python3 autorec/recorder_node.py --dataset sim --root $OUT --color red --logger_config $CFG < /tmp/keys > /tmp/rec.log 2>&1 &
REC=$!
sleep 4
python3 scripts/fake_teleop.py --cycles 4 --rest 3 --move 6 &
FT=$!
sleep 22; echo d >&3        # discard the 2nd episode (saved at ~19 s)
wait $FT; sleep 3
kill -INT $REC; wait $REC || true
tr '\r' '\n' < /tmp/rec.log | grep -v '^\[' | tail -25
echo "---- worker.log tail"; tail -5 $OUT/sim/worker.log || true
python3 scripts/report.py $OUT/sim --sheet
N=$(ls $OUT/sim/processed_10hz/*.h5 2>/dev/null | wc -l)
echo "episodes: $N"; ls $OUT/sim; ls $OUT/sim/_bags
D=$(ls $OUT/sim/processed_10hz_discarded/*.h5 2>/dev/null | wc -l)
echo "discarded: $D"; grep -q Traceback /tmp/rec.log && { echo "traceback in recorder log"; exit 1; }
test "$N" -eq 3 -a "$D" -eq 1 && echo "SIM TEST PASSED" || { echo "SIM TEST FAILED"; exit 1; }
