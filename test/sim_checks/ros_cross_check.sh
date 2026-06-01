#!/usr/bin/env bash
# Cross-container ROS 2 topic check (run on the host).
# Confirms a sim-published topic is visible AND carries a payload in BOTH the
# sim-platform and g1-agent containers — the mandated "test between dockers".
#
# Usage: bash test/sim_checks/ros_cross_check.sh /livox/lidar
set -u
TOPIC="${1:?usage: ros_cross_check.sh <topic>}"
for C in sim-platform g1-agent; do
  echo "================= [$C] ${TOPIC} ================="
  docker exec "$C" bash -lc "
    source /opt/ros/humble/setup.bash 2>/dev/null
    echo '--- listed? ---'; ros2 topic list 2>/dev/null | grep -Fx '${TOPIC}' || echo 'NOT LISTED'
    echo '--- type ---';    ros2 topic type '${TOPIC}' 2>/dev/null || echo 'no type'
    echo '--- hz (5s) ---';  timeout 7 ros2 topic hz '${TOPIC}' 2>&1 | grep -E 'average rate|no new messages|does not appear' | head -2
    echo '--- echo --once (header) ---'; timeout 8 ros2 topic echo --once '${TOPIC}' 2>&1 | head -16
  "
done
