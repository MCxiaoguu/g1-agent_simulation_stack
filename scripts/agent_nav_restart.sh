#!/usr/bin/env bash
# Cleanly (re)start the agent sim nav stack in the g1-agent container.
# Kills the prior ros2 launch + nodes (bracket-regex avoids self-matching the kill cmd),
# then relaunches g1_agent_sim.launch.py detached. Pass "agent:=true" args after the
# script name to also start the LLM agent_node (needs GEMINI_API_KEY).
#
# Usage (from host, repo root):  bash scripts/agent_nav_restart.sh [extra ros2-launch args]
EXTRA="${*:-}"
docker exec g1-agent bash -lc '
  pkill -INT -f "[r]os2 launch"; sleep 4
  for p in "[r]os2 launch" "[r]tabmap" "[i]cp_odometry" "[n]av2point" "[d]ijkstra" \
           "[p]ixel_to_pose" "[s]tatic_transform" "[r]obot_state_pub" "[m]otion_mode" \
           "[f]oxglove" "[a]gent_node"; do
    pkill -9 -f "$p" 2>/dev/null
  done
  sleep 2'
# Source /ros2_ws/.env (GEMINI_API_KEY / OPENAI_API_KEY) so `agent:=true` can start the LLM
# agent_node + dashboard (:8080). .env is gitignored; absent on the real robot -> harmless.
docker exec -d g1-agent bash -lc "export PATH=/usr/bin:/usr/local/bin:\$PATH; source /opt/ros/humble/setup.bash; cd /ros2_ws && source install/setup.bash && { [ -f /ros2_ws/.env ] && set -a && . /ros2_ws/.env && set +a; }; ros2 launch src/g1_agent_bringup/launch/g1_agent_sim.launch.py ${EXTRA} > /ros2_ws/.nav.log 2>&1"
echo "agent nav (re)started ${EXTRA} -> /ros2_ws/.nav.log"
