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

- Result: _pending probe run_
