#!/bin/bash
# Headless online_motion_planner demo (CPU only). Env: GOAL="x y z yaw", START="x y z yaw",
# MODEL (urdf.xacro path, default CPU sonar model), SIM_TIMEOUT (sim s, default 900), TIMEOUT (wall s, default 2400), RESULTS (dir).
set -o pipefail
source /catkin_ws/devel/setup.bash
export OMP_DOCKER=/catkin_ws/src/online_motion_planner_repo/docker
export RESULTS=${RESULTS:-/tmp/omp_results}; mkdir -p "$RESULTS"
read -r SX SY SZ SYAW <<< "${START:--185 55 -85 0}"
PORT=$(echo "${ROS_MASTER_URI:-http://localhost:11311}" | sed -E 's#.*:([0-9]+)/?$#\1#')
echo "[demo] ROS master port $PORT, start ($SX,$SY,$SZ,$SYAW), goal (${GOAL:-60 20 -85 0})"
roscore -p "$PORT" > "$RESULTS/roscore.log" 2>&1 &
sleep 4
roslaunch --wait "$OMP_DOCKER/launch/demo.launch" x:=$SX y:=$SY z:=$SZ yaw:=$SYAW model:="${MODEL:-$OMP_DOCKER/urdf/eca_a9_cpu.urdf.xacro}" > "$RESULTS/roslaunch.log" 2>&1 &
LPID=$!
python3 "$OMP_DOCKER/scripts/omp_demo_monitor.py"
RC=$?
echo "[demo] planner log excerpt:"; grep -a -E "calculation cost|REPLAN|Collision|Failed|Reached" "$RESULTS/roslaunch.log" | sed 's/\x1b\[[0-9;]*m//g' | tail -n 15
kill -INT $LPID 2>/dev/null; sleep 5; pkill -9 -f gzserver 2>/dev/null; kill %1 2>/dev/null
exit $RC
