# simulation-platform

Simulation Platform for agent, VLA, and nav development.

## Prerequisites

- Docker with [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- GPU (tested on RTX 6000 Ada)
- IsaacLab checked out at the **v2.1.1** branch inside `IsaacLab/`

## 1. Build the Docker images

### 1a. Build the IsaacLab ROS2 base image

```bash
cd IsaacLab
python docker/container.py build ros2
```

The first run prompts about X11 forwarding. On a headless / SSH host answer **N** (or set
`x11_forwarding_enabled = 0` in `docker/.container.cfg`).

### 1b. Build the sim-platform overlay

```bash
cd ..   # back to simulation-platform/
docker build -t sim-platform .
```

The overlay adds CycloneDDS, `unitree_sdk2_python`, pyzmq, and backfills the missing
`isaaclab` core package from the base image. See `Dockerfile` for details.

## Run sim + agent together (Docker Compose)

`docker-compose.yml` brings up the sim container **and** the g1-agent ROS 2 container
side-by-side. They share the host network namespace, so DDS and ZMQ traffic flows
between them with no extra wiring.

```bash
# One-time on an x86_64 host: register arm64 emulation (the agent image is arm64)
docker run --privileged --rm tonistiigi/binfmt --install arm64

# Build + start both (requires the isaac-lab-ros2 base image from step 1a above)
docker compose up -d --build

# Useful variants
docker compose up -d sim                # sim only
docker compose run --rm agent bash      # throwaway shell in the agent
docker compose exec agent bash          # shell into the running agent
docker compose down                     # stop & remove both
```

The containers are **persistent** (named `sim-platform` / `g1-agent`, not `--rm`), so
they survive until `docker compose down`. The agent service bind-mounts your g1-agent
checkout — defaults to the sibling dir `../g1-agent`, override with
`G1_AGENT_PATH=/path/to/g1-agent`.

**Cross-container comms.** Both services run `network_mode: host` + `ipc: host`:

- **Robot control + camera** — the agent talks to the sim over `unitree_sdk2_python`
  (CycloneDDS-direct) for control and ZMQ (ports 6000/6001) for images. This is the real
  data path; it does **not** use the rclpy RMW layer.
- **rclpy ROS 2 graph** — both containers are pinned to `rmw_fastrtps_cpp` with a
  UDP-only transport profile (`configs/fastdds_udp.xml`). Matching the RMW vendor is
  required for ROS 2 **services** to work across the containers (fastrtps and cyclonedds
  services do not interoperate), and UDP-only sidesteps FastDDS's shared-memory
  transport, which fails under `ipc: host`.

The detailed manual single-container workflow (for debugging the sim alone) is in the
sections below.

## Quickstart — natural-language agent in the sim

Runs the **unmodified g1-agent** against the sim exactly as on the real Unitree G1: you type
a natural-language command and the Gemini brain walks the G1 through the warehouse. The agent
sees the same ROS 2 topics, talks the same `:9876`/ZMQ control link, and runs the same launch
it uses on hardware — only the bottom-layer drivers are swapped for the sim.

### 0. One-time setup

```bash
# arm64 emulation for the agent image (x86_64 host, once)
docker run --privileged --rm tonistiigi/binfmt --install arm64

# Gemini API key for the agent's LLM brain. Lives in the g1-agent checkout (gitignored).
# OPENAI_API_KEY is only used by the real robot's TTS — a dummy string is fine in sim.
cat > ../g1-agent/.env <<'EOF'
export GEMINI_API_KEY=YOUR_GEMINI_KEY_HERE
export OPENAI_API_KEY=sk-dummy-not-used-in-sim
EOF

# Build + start both containers (persistent — survive until `docker compose down`)
docker compose up -d --build

# Build the agent ROS 2 workspace (once, ~3 min; the script prepends /usr/bin to PATH so
# conda's toolchain doesn't shadow system ROS)
docker compose exec -T agent bash -lc 'cd /ros2_ws && bash scripts/build_packages.sh'

# Install this sim package into the sim container's Isaac python (once)
docker compose exec -T sim /workspace/isaaclab/isaaclab.sh -p -m pip install \
  --no-build-isolation -e /workareas/simulation-platform
```

> **Which container?** `docker compose` runs two: **`sim-platform`** (Isaac Sim, this repo) and
> **`g1-agent`** (the ROS 2 agent, the `../g1-agent` repo). Rule of thumb: **sim** work →
> `sim-platform`; **agent** work → `g1-agent`. The wrapper scripts (`scripts/sim_restart.sh`)
> run **from the host** and `docker exec` into the right container for you. Bare
> `isaaclab.sh -p …` lines run **inside `sim-platform`** (`docker compose exec sim …` or
> `docker exec -it sim-platform bash` first); `ros2 …` / agent lines run **inside `g1-agent`**.

### 1. Launch the sim (Isaac Sim + ROS 2 bridge + G1 in the warehouse) — **sim-platform**

```bash
# Boots Isaac Sim headless with the full warehouse, the G1, and the ROS 2 sensor bridge
# (/clock, /livox/lidar, camera, /joint_states, ground-truth /rtabmap/odom + TF).
# ~2 min — wait for "Entering main loop" in docs/logs/_serve1.txt.
bash scripts/sim_restart.sh configs/scenes/serve_g1_ros.yaml

# Motion bridge: the agent's :9876 TCP control link (stands in for the real robot's
# lerobot_bridge) -> ZMQ cmd_vel -> the G1's base in the sim.
docker exec -d sim-platform bash -lc 'cd /workareas/simulation-platform && PYTHONPATH=src \
  /workspace/isaaclab/_isaac_sim/python.sh -m bridge.sim_motion_bridge \
  > docs/logs/_motion_bridge.log 2>&1'
```

### 2. Launch the agent — from the **g1-agent** container

The agent is launched from **its own repo** ([`../g1-agent`](../g1-agent)), **inside the
`g1-agent` container** — the same `ros2 launch` the real robot uses, with the sim standing in
for the hardware (sensors + the `:9876` motion bridge above). `agent:=true` also starts the
Gemini brain + dashboard (`:8080`, reads `../g1-agent/.env`). Wait ~60 s for "Agent node ready".

```bash
# Runs g1_agent_bringup/g1_agent_sim.launch.py inside the g1-agent container (foreground;
# Ctrl+C to stop). Re-running cleanly kills any prior launch first.
docker exec -it g1-agent ./scripts/run_agent_sim.sh agent:=true
```

Brings up `robot_state_publisher`, `rtabmap` SLAM, `nav2point`, `dijkstra_planner`,
`pixel_to_pose`, `motion_mode_manager`, `foxglove_bridge`, and (with `agent:=true`) `agent_node`.
See the [agent repo's README](../g1-agent/README.md) for the underlying `ros2 launch`, the
nav-only invocation, and the real-robot variant (`run_agent.sh`).

### 3. Command the agent — natural language over ROS (identical to the real robot)

```bash
docker compose exec -T agent bash -lc 'source /opt/ros/humble/setup.bash && cd /ros2_ws && \
  source install/setup.bash && \
  ros2 topic pub --once /agent_node/user_input std_msgs/String "{data: \"walk through the warehouse\"}" && \
  ros2 topic pub --once /agent_node/start std_msgs/Empty "{}"'

# stop / resume the agent loop
#   ros2 topic pub --once /agent_node/stop  std_msgs/Empty "{}"
#   ros2 topic pub --once /agent_node/start std_msgs/Empty "{}"
```

The Gemini planner reads the camera, picks floor waypoints, and `nav2point` walks the robot
there — looping until you stop it. (You can also use the dashboard's text box + click-to-navigate.)

### 4. Watch it

| View | Address | Shows |
|---|---|---|
| **Dashboard** | `http://<host>:8080` | the camera the LLM reasons over + start/stop/click-to-navigate |
| **Foxglove** | `ws://<host>:8765` (desktop app) | 3D: `/map`, `/tf`, `/livox/lidar`; Image: `/camera/camera/color/image_raw` |

On a remote host, reach these over Tailscale (`http://<tailscale-ip>:8080`) or an SSH tunnel
(`ssh -L 8080:localhost:8080 -L 8765:localhost:8765 user@host`). Foxglove needs the **desktop**
app — the hosted web app blocks insecure `ws://`.

### How the sim stands in for the real robot

| Plane | Real robot | Sim |
|---|---|---|
| Perception | Livox lidar + RealSense + robot TF | Isaac RTX lidar + camera on the **same** ROS topics |
| Odometry | `icp_odometry` (lidar SLAM) | ground-truth `/rtabmap/odom` from the sim (`use_external_odom:=true`) |
| Control | lerobot + locomotion policy → `LowCmd_` | `sim_motion_bridge` (:9876) → ZMQ cmd_vel → kinematic base |
| Brain | `agent_node` (Gemini) | **identical — unchanged** |

The only sim-specific agent config (so the stock stack runs under arm64/QEMU emulation):
`g1_navigation/config/rtabmap.yaml` is lidar-only with `wait_for_transform: 2.0`, and the
sim launch passes `use_external_odom:=true`. Everything else in the agent is unmodified.
Full design notes + the build log: `docs/logs/2026-06-01-ros2-sim-bridge-impl.md`.

## 2. Run the container

```bash
cd ~/simulation-platform

docker run -it --rm \
  --name sim-platform-debug \
  --network host \
  --gpus '"device=0"' \
  --entrypoint bash \
  -e ACCEPT_EULA=Y \
  -e OMNI_KIT_ALLOW_ROOT=1 \
  -v "$PWD":/workareas/simulation-platform \
  -w /workareas/simulation-platform \
  sim-platform
```

Notes:
- `--entrypoint bash` is only needed if you haven't rebuilt after the ENTRYPOINT fix.
  After rebuild, plain `docker run ... sim-platform` drops into bash.
- `--gpus '"device=0"'` pins to GPU 0. Use `--gpus all` for all GPUs.
- `--network host` exposes all ports (WebRTC on 8211, DDS discovery, etc.).
- The bind mount at `/workareas/simulation-platform` lets you edit code on the host
  and see changes inside the container instantly.

## 3. One-time setup — inside the **sim-platform** container

Enter it with `docker compose exec sim bash` (or `docker exec -it sim-platform bash`), then run:

```bash
# Install the simulation-platform package (editable)
/workspace/isaaclab/isaaclab.sh -p -m pip install --no-build-isolation -e /workareas/simulation-platform

# Verify
/workspace/isaaclab/isaaclab.sh -p -c "import cli, scene, robot, bridge, ros2; print('OK')"
```

**Important:** always use `/workspace/isaaclab/isaaclab.sh -p` to run Python, not the
host-mounted `IsaacLab/isaaclab.sh` (which lacks the `_isaac_sim` symlink).

## 4. Load a scene — inside the **sim-platform** container

### NVIDIA sample scenes (recommended starting point)

Pre-configured scene configs are in `configs/scenes/`. Assets download from NVIDIA's
S3 CDN on first load and are cached automatically.

```bash
# Load the warehouse and stream via WebRTC
/workspace/isaaclab/isaaclab.sh -p -m cli \
  load --config configs/scenes/warehouse.yaml --stream
```

Once you see `Streaming server started` and `Scene loaded`, connect from your browser:

```
http://tahiti.eecs.berkeley.edu:8211/streaming/webrtc-client
```

Available scenes:

| Config file | Scene |
|---|---|
| `configs/scenes/warehouse.yaml` | Simple warehouse with shelving |
| `configs/scenes/warehouse_full.yaml` | Full warehouse with more props |
| `configs/scenes/hospital.yaml` | Hospital corridor |

### Scene with a robot

```bash
# G1-D in warehouse (local URDF, convert first — see section 5)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  load --config configs/scenes/warehouse_g1d.yaml --stream

# Standard G1 in warehouse (CDN asset, no conversion needed)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  load --config configs/scenes/warehouse_g1.yaml --stream
```

Available robot configs:

| Config file | Robot | Scene |
|---|---|---|
| `configs/scenes/warehouse_g1d.yaml` | G1-D (local URDF→USD) | Warehouse |
| `configs/scenes/warehouse_g1.yaml` | G1 (NVIDIA CDN) | Warehouse |

See `assets/README.md` for how to write scene config YAMLs and the full schema reference.

### CLI reference

```bash
# Load + stream (keeps alive for WebRTC viewing)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  load --config <config.yaml> --stream

# Load + exit (validation / CI — prints prim count and exits)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  load --config <config.yaml>

# Load + run physics (starts everything needed to control robot)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  serve --config <config.yaml>
```

## 5. Convert assets

All conversion commands must run from `/workspace/isaaclab` inside the container
(or use the full path to the script).

### URDF to USD (robots)

```bash
cd /workspace/isaaclab
./isaaclab.sh -p scripts/tools/convert_urdf.py \
  /workareas/simulation-platform/assets/robots/g1_d_description/g1_d.urdf \
  /workareas/simulation-platform/assets/robots/g1_d_description/g1_d.usd \
  --merge-joints
```

### GLB to USD (scenes / props)

```bash
cd /workspace/isaaclab
./isaaclab.sh -p scripts/tools/convert_mesh.py \
  /workareas/simulation-platform/assets/input.glb \
  /workareas/simulation-platform/assets/output.usd \
  --collision-approximation convexDecomposition \
  --mass 0.0
```

Avoid `--make-instanceable` for complex GLB scenes — it splits meshes into
separate `props/*.usd` files with broken absolute-path references.

## Project structure

```
simulation-platform/
├── Dockerfile                          # sim-platform overlay on isaac-lab-ros2
├── agent.Dockerfile                    # g1-agent image (copy of g1-agent/Dockerfile, arm64)
├── docker-compose.yml                  # brings up sim + agent together (host net)
├── pyproject.toml                      # pip-installable package
├── configs/
│   ├── fastdds_udp.xml                 # FastDDS UDP-only profile (SHM off under ipc:host)
│   └── scenes/                         # scene config YAMLs
│       ├── warehouse.yaml
│       ├── warehouse_full.yaml
│       └── hospital.yaml
├── src/                               # modules live flat here (PYTHONPATH=src, run -m cli)
│   ├── cli.py                          # entry point (load / serve, WebRTC)
│   ├── scene/
│   │   ├── config.py                  # SceneConfig + RobotConfig dataclass + YAML loader
│   │   ├── loader.py                  # SceneLoader (opens USD, verifies prims)
│   │   └── sim_app.py                 # AppLauncher boot wrapper
│   ├── robot/                         # g1.py serve loop (DDS/ZMQ + sim.step) + g1d_cfg
│   ├── bridge/                        # DDS<->ZMQ serialization + sim_motion_bridge (:9876)
│   ├── ros2/                          # Isaac-native ROS2 pub (GT odom, /tf, lidar, camera)
│   ├── utils/
│   │   └── retry.py                   # exponential-backoff decorator
│   └── unitree_bridge/                # vendored from unitree_sim_isaaclab (Apache-2.0)
│       ├── dds/                       # DDS comms (G1, gripper, dex3, inspire)
│       ├── action_provider/           # action source dispatcher
│       ├── layeredcontrol/            # low-level control wrapper
│       ├── robots/                    # robot configs
│       ├── tasks/                     # task definitions (g1_tasks, common_*)
│       ├── tools/                     # USD tools, data conversion
│       └── sim_main.py               # Unitree's entry point (reference)
├── IsaacLab/                          # submodule (v2.1.1 branch)
├── unitree_sim_isaaclab_for_reference_only/   # reference clone (gitignored)
├── assets/                            # USD/GLB scene files (gitignored)
└── NOTICE                             # Apache-2.0 attribution for vendored code
```

## Architecture

```
Ray worker (bare-bones)          ← orchestrates via host docker socket
  │
  ├── Sim container (this repo)  ← Isaac Sim + Isaac Lab + ROS2 + DDS + ZMQ
  │     Two entrances:
  │       • ROS2 topics → Agent
  │       • gym-over-ZMQ → VLA
  │
  ├── Agent container (G1-Agent) ← ROS2 nav stack, swaps bottom-layer drivers
  │
  └── VLA container (GR00T-Memory) ← lerobot + transformers, talks ZMQ to sim
```

No Ray inside the sim container. The sim talks to non-ROS clients (VLA) via
CycloneDDS (`unitree_sdk2_python`) + pyzmq, avoiding the rclpy/Kit event-loop
conflict.
