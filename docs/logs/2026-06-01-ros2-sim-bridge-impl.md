# ROS 2 Sim Bridge — Implementation Log

Running notes for executing `docs/superpowers/plans/2026-06-01-ros2-sim-bridge.md`.
Chronological. Each entry: what I did, what I observed, what FAILED, what I changed, why.
Cross-container tests recorded for **both** `sim` and `agent` containers (the rule: a step
isn't done until the agent container sees the data).

- **Branch (sim repo):** `feat/ros2-sim-bridge`. Commit every step here.
- **Agent repo** (`~/g1-agent`): minimal edits only (sim-device package / config / sim-time);
  commit on milestones.
- Logs live in `docs/logs/` (repo uses `docs/`; `.gitignore`'s `logs/` is negated for this path).

### SUCCESS CRITERIA (end goal, user-stated)
The **unmodified** agent nav stack issues a navigation task and **the robot physically
moves to the point in the Isaac sim**, cross-container via docker compose, exactly like the
real robot — observable in foxglove. This means the whole loop must close:
`agent nav → {lx,ly,rx,ry}/:9876 → lerobot+GR00T/Holosoma policy → LowCmd_ ZMQ:6000 → sim
applies → robot WALKS → sensors update → SLAM/nav continues`. **Robot-must-move** is a
hard deliverable (locomotion policy must yield stable gait in sim physics). Agent repo:
minimal edits only (sim-device pkg / config / sim-time). Logs at every step; commit each
step (sim repo) / milestones (agent repo).

---

## 2026-06-01

### 00 — Recon
- `docker compose ps`: `sim-platform` (Isaac Sim, idle `/bin/bash`) + `g1-agent` (ROS 2 Humble) both up, persistent. Reuse — never `--rm`.
- Compose env (both services): `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds_udp.xml` (UDP-only, SHM off — needed under `ipc:host`), `ROS_DOMAIN_ID=0`, `network_mode: host`. Cross-container ROS 2 topics+services verified working by the user → do NOT undo fastrtps/UDP.
- Control plane is separate: `unitree_sdk2py` CycloneDDS-direct + ZMQ 6000/6001 (images/control) — unaffected by the rclpy RMW.
- Agent runs `linux/arm64` under QEMU (slow). Bind-mounts `../g1-agent` → `/ros2_ws`.
- `configs/scenes/serve_g1.yaml` exists (standard G1). No `serve_g1_ros.yaml` yet.
- Shells: `docker compose exec -T sim bash -lc '…'` / `docker compose exec -T agent bash -lc '…'`.

### 01 — Stage 0 spike: validate Isaac 4.5 ROS 2 OmniGraph node-type strings
The plan's #1 risk: node-type strings are from Isaac 5.1 docs; we run 4.5. Probe
(`test/sim_checks/ros2_api_probe.py`) boots Kit headless, enables `isaacsim.ros2.bridge`,
tries to CREATE each candidate node type (the real validity test), imports `rclpy`, and
locates RTX lidar config JSONs.

- **Result (run 1):** `enable_extension` → True, but EVERY `isaacsim.ros2.bridge.*` node
  FAILED ("unrecognized type … extension not loaded") and `rclpy` import FAILED. The
  `omni.graph.action.*` and `isaacsim.core.nodes.*` nodes were OK.
- **Root cause (diagnosed, not assumed):** the bridge's internal ROS 2 libs live at
  `/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib` (has `librcl.so`, `librmw_fastrtps_cpp.so`,
  internal rclpy `cpython-310`) but are **not** on `LD_LIBRARY_PATH`. `ROS_DISTRO` is empty
  (good — so Isaac should use internal libs), `/opt/ros/humble` exists (system, py3.10).
  Classic #187 `LD_LIBRARY_PATH` issue.
- **Fix → `scripts/run_sim_serve.sh`:** exports
  `LD_LIBRARY_PATH+=/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib`, keeps `ROS_DISTRO`
  empty, then runs serve.
- **Result (run 2, with the fix):** ALL 12 node types create-OK **and** `rclpy` imports
  OK. → every node-type string in the plan is correct; recorded in
  `docs/ros-bridge/isaac-ros2-api-notes.md`.
- **LiDAR config:** no Livox/Unitree profile in 4.5; using Ouster `OS0_REV7_128ch10hz512res`
  (dense 360°×90° 10 Hz) as a PointCloud2 proxy — fine for ICP/costmaps.

### 02 — Agent workspace setup (build)
- `/ros2_ws/install` did not exist, livox submodule empty, no `.env`. So "set up the agent
  folder" = colcon build. rtabmap_slam/rtabmap_odom/nav2_bringup/robot_state_publisher/
  foxglove_bridge/joint_state_publisher are all already in the agent image. g1_navigation
  does NOT build-depend on livox.
- **Build run 1 FAILED:** `g1_agent_msgs` cmake error "Package 'rcutils' exports the library
  'rcutils' which couldn't be found". Root cause: I didn't prepend `/usr/bin` to PATH, so
  conda's toolchain shadowed system ROS (`build_packages.sh` does
  `export PATH=/usr/bin:/usr/local/bin:$PATH` first).
- **Build run 2 OK** (with the PATH fix, skipping the slow livox C++ build):
  g1_agent_msgs + g1_agent_brain + g1_motion_modes + g1_navigation + g1_agent_bringup all
  built; `install/` populated.
- No `GEMINI_API_KEY`/`OPENAI_API_KEY` on the host → the LLM brain (`agent_node`) can't run.
  Plan: drive navigation by directly activating `navigate_to_point` via the
  `motion_mode_manager` service (bypasses the LLM) to prove the loop; full dashboard needs
  the user's key.

### 03 — v1a implement: /clock + /joint_states + RTX LiDAR (+ dex3 lowstate fix)
New `src/simulation_platform/ros2/{__init__,config,bridge}.py`:
- `config.py` — `Ros2Config.from_extras(extras)` (Kit-free).
- `bridge.py` — `Ros2SensorBridge`: one OmniGraph ActionGraph (OnImpulseEvent →
  ROS2PublishClock + ROS2PublishJointState; OnImpulseEvent → IsaacSimulationGate →
  ROS2RtxLidarHelper), RTX lidar created via `IsaacSensorCreateRtxLidar` + render product.
  `tick()` pulses the impulse each `sim.step()`. Publish-only (no rclpy).
`robot/g1.py` (the only sim-loop edits): enable ext + build bridge post-boot (gated on
`extras.ros2.enable`), `ros2.tick()` after `robot.update(dt)`, `build_hand_state()` →
`left/right_hand_state` in the :6001 lowstate (dex3 connect fix), shutdown in `finally`.
`bridge/g1_constants.py` — `build_hand_state()` helper.
`configs/scenes/serve_g1_ros.yaml` — standard G1 + `extras.ros2` (lidar on, camera off).
All 4 edited files `py_compile` clean. Serve launched via the wrapper → verifying topics
next (sim container, then agent container).
