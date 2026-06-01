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

## 3. One-time setup inside the container

```bash
# Install the simulation-platform package (editable)
/workspace/isaaclab/isaaclab.sh -p -m pip install --no-build-isolation -e /workareas/simulation-platform

# Verify
/workspace/isaaclab/isaaclab.sh -p -c "import simulation_platform; print('OK')"
```

**Important:** always use `/workspace/isaaclab/isaaclab.sh -p` to run Python, not the
host-mounted `IsaacLab/isaaclab.sh` (which lacks the `_isaac_sim` symlink).

## 4. Load a scene

### NVIDIA sample scenes (recommended starting point)

Pre-configured scene configs are in `configs/scenes/`. Assets download from NVIDIA's
S3 CDN on first load and are cached automatically.

```bash
# Load the warehouse and stream via WebRTC
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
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
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
  load --config configs/scenes/warehouse_g1d.yaml --stream

# Standard G1 in warehouse (CDN asset, no conversion needed)
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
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
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
  load --config <config.yaml> --stream

# Load + exit (validation / CI — prints prim count and exits)
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
  load --config <config.yaml>

# Load + run physics (starts everything needed to control robot)
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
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
├── pyproject.toml                      # pip-installable package
├── configs/
│   └── scenes/                         # scene config YAMLs
│       ├── warehouse.yaml
│       ├── warehouse_full.yaml
│       └── hospital.yaml
├── src/
│   ├── simulation_platform/            # our package
│   │   ├── cli.py                      # entry point (load scenes, WebRTC)
│   │   ├── scene/
│   │   │   ├── config.py              # SceneConfig dataclass + YAML loader
│   │   │   ├── loader.py             # SceneLoader (opens USD, verifies prims)
│   │   │   └── sim_app.py            # AppLauncher boot wrapper
│   │   └── utils/
│   │       └── retry.py              # exponential-backoff decorator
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
