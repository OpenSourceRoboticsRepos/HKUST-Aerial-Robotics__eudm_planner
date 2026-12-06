#!/bin/bash
# Headless EUDM closed-loop demo: roscore -> planner + AI agents -> simulator -> monitor.
set -u
WS=${EUDM_WS:-/root/ws}
PORT=${ROS_MASTER_PORT:-11492}
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
source "${WS}/devel/setup.bash"
LOG=/tmp/eudm_demo; mkdir -p $LOG
echo "[demo] workspace: ${WS}  (eudm_planner source: $(rospack find eudm_planner))"
echo "[demo] ROS master port ${PORT}, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}, duration ${DURATION:-60} s"

roscore -p "${PORT}" > $LOG/roscore.log 2>&1 &
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

roslaunch -p "${PORT}" /root/demo/demo.launch > $LOG/planners.log 2>&1 &
sleep 5
roslaunch -p "${PORT}" /root/demo/sim.launch > $LOG/sim.log 2>&1 &
sleep 2

python /root/demo/monitor.py
RC=$?

echo "[demo] ---- planner log excerpt (EUDM) ----"
grep -a "\[EudmPlanner\]\|\[Eudm\]\|\[HMI\]\|Ssc planner succeed" $LOG/planners.log | tail -n 8
echo "[demo] planner log lines: $(wc -l < $LOG/planners.log); errors/crashes: $(grep -ac 'process has died\|Segmentation\|Aborted' $LOG/planners.log $LOG/sim.log | paste -sd' ')"
kill %3 %2 2>/dev/null; sleep 2; kill %1 2>/dev/null; wait 2>/dev/null
exit $RC
