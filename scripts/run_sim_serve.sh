#!/usr/bin/env bash
# Launch the sim `serve` with Isaac's ROS 2 bridge libs on LD_LIBRARY_PATH.
#
# isaacsim.ros2.bridge ships its own ROS 2 (Humble) .so set + an internal rclpy
# under .../humble/{lib,rclpy}. Without that lib dir on LD_LIBRARY_PATH the
# extension "enables" (enable_extension returns True) but registers ZERO
# OmniGraph nodes and rclpy fails to import — the #187 LD_LIBRARY_PATH issue.
# ROS_DISTRO is intentionally left empty so Isaac uses these internal libs rather
# than /opt/ros/humble (system Humble would ABI-clash with Isaac's Python).
#
# Usage (inside the sim container):
#   bash scripts/run_sim_serve.sh --config configs/scenes/serve_g1_ros.yaml
set -euo pipefail

BRIDGE_LIB="/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:${BRIDGE_LIB}"

# Make the package importable without relying on a pip editable install being present
# in this particular container image.
export PYTHONPATH="/workareas/simulation-platform/src:${PYTHONPATH:-}"

# Install the bundled Livox Mid-360 lidar profile into Isaac's searched config root. The RTX
# profile reader (omni.sensors.nv.profile_reader) only scans the registered vendor subdirs
# (Ouster/*, HESAI, Velodyne, ...) plus the lidar_configs/ ROOT -- not arbitrary paths -- so a
# custom profile must sit at the root to resolve by name. configs/lidar/Mid360.json -> "Mid360".
# (The OS1 ±22.5° profile, tilted to the robot's -40° neck, only scanned the floor and never saw
# tall obstacles; the Mid-360's -7°..+52° FOV does -- see configs/lidar/Mid360.json.)
LIDAR_ROOT="/isaac-sim/exts/isaacsim.sensors.rtx/data/lidar_configs"
if [ -d "$LIDAR_ROOT" ]; then
  cp -f /workareas/simulation-platform/configs/lidar/Mid360.json "$LIDAR_ROOT/Mid360.json" 2>/dev/null || true
fi

exec /workspace/isaaclab/isaaclab.sh -p -m cli serve "$@"
