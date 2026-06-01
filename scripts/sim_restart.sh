#!/usr/bin/env bash
# Cleanly restart the sim `serve` in the sim-platform container.
# Kills any existing serve WITHOUT self-matching (the [_] regex trick keeps the kill
# pattern from matching this script's own command line), then relaunches detached.
#
# Usage (from the host, repo root):
#   bash scripts/sim_restart.sh [configs/scenes/serve_g1_ros.yaml]
CFG="${1:-configs/scenes/serve_g1_ros.yaml}"
docker exec sim-platform bash -lc 'pkill -9 -f "simulation[_]platform.cli"; pkill -9 -f "isaaclab[.]sh"; sleep 5'
docker exec -d sim-platform bash -lc "cd /workareas/simulation-platform && bash scripts/run_sim_serve.sh --config ${CFG} > docs/logs/_serve1.txt 2>&1"
echo "sim serve restarting with ${CFG} -> docs/logs/_serve1.txt"
