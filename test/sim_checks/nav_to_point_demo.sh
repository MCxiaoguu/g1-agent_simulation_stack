#!/usr/bin/env bash
# Autonomous navigate-to-point demo (cross-container, no LLM).
# Preconditions: sim running serve_g1_ros.yaml; agent nav up (g1-agent repo: scripts/run_agent_sim.sh);
# rtabmap publishing /map + map->odom TF; sim_motion_bridge alive on :9876.
#
# Fires the agent's REAL motion-mode service to navigate to a floor pixel, then traces every
# link of the autonomous chain so we can see exactly where the robot's motion comes from:
#   activate navigate_to_point (pixel) -> pixel_to_pose (depth+TF) -> /g1_nav2point/goal
#   -> dijkstra_planner (/map) -> /g1_nav2point/path -> nav2point (pure-pursuit + /rtabmap/odom)
#   -> /g1_nav2point/auto_joy -> motion_mode_manager tick -> :9876 -> ZMQ cmd_vel -> kinematic base.
#
# Usage:  bash test/sim_checks/nav_to_point_demo.sh [PIXEL_X] [PIXEL_Y]
#   PIXEL_X/Y are 0..1000 normalized (navigate_to_point rescales to the camera image).
#   Default 625 937 ~ lower-center of the 640x480 image = open floor ahead of the robot.
set -u
PX="${1:-625}"; PY="${2:-937}"
# PATH=/usr/bin first so `python3` is system 3.10 (matches rclpy's C ext), not conda's 3.13.
A() { docker exec g1-agent bash -lc "export PATH=/usr/bin:/usr/local/bin:\$PATH; source /opt/ros/humble/setup.bash 2>/dev/null; cd /ros2_ws && source install/setup.bash 2>/dev/null; $*"; }

echo "=== preflight: /map + map->odom TF + bridge ==="
A 'timeout 8 ros2 topic echo --once /map 2>&1 | grep -E "resolution:|width:|height:" | head -3 || echo "NO /map"'
A 'timeout 6 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -A1 Translation | head -2 || echo "NO map->odom"'
docker exec sim-platform bash -lc 'pgrep -af "[s]im_motion_bridge" >/dev/null && echo "bridge :9876 UP" || echo "bridge DOWN"'

echo "=== odom BEFORE ==="
A 'timeout 8 ros2 topic echo --once /rtabmap/odom 2>&1 | grep -E "x:|y:" | head -2'

echo "=== ACTIVATE navigate_to_point pixel=($PX,$PY) ==="
A "python3 scripts/sim_activate_mode.py navigate_to_point '{\"x\": $PX, \"y\": $PY, \"angle\": 0}'"

echo "=== trace chain (each should publish) ==="
A 'timeout 6 ros2 topic echo --once /g1_nav2point/goal 2>&1 | grep -E "x:|y:" | head -2 || echo "NO goal"'
A 'timeout 8 ros2 topic echo --once /g1_nav2point/path 2>&1 | grep -cE "position:" | sed "s/^/path waypoints: /" || echo "NO path"'
A 'timeout 8 ros2 topic hz /g1_nav2point/auto_joy 2>&1 | grep -E "average rate|does not appear" | tail -1'

echo "=== let it drive (35s) ==="
for i in $(seq 1 35); do sleep 1; done

echo "=== odom AFTER (robot should have moved toward goal) ==="
A 'timeout 8 ros2 topic echo --once /rtabmap/odom 2>&1 | grep -E "x:|y:" | head -2'
echo "=== sim kinematic-base activity (KIN = cmd_vel applied) ==="
docker exec sim-platform bash -lc 'tail -60 /workareas/simulation-platform/.serve.log 2>/dev/null | grep -iE "KIN|cmd_vel" | tail -4 || echo "(no serve log marker)"'
