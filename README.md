# simulation-platform

Isaac Sim-based simulation platform for Unitree G1 humanoid robots. Provides a headless GPU-rendered environment with DDS and ROS2 interfaces for walking policies, navigation stacks, and VLM-based agents.

## Architecture

The system is decomposed into four composable concerns:

```
┌─────────────────────────────────────────────────────────────┐
│  CLI (cli.py)                                               │
│  Parses --task, --robot, --serve, --stream                  │
│  Boots Isaac Sim, then dispatches to the main loop          │
└───────────────────────────┬─────────────────────────────────┘
                            │
┌───────────────────────────▼─────────────────────────────────┐
│  Main Loop (loop.py)                                        │
│  Robot-agnostic, sensor-agnostic.                           │
│  Owns: SimulationContext, InteractiveScene, render cadence, │
│        OmniGraph (clock + sensor nodes), RTF diagnostics    │
└──────┬────────────────────┬──────────────────────┬──────────┘
       │                    │                      │
┌──────▼──────┐   ┌────────▼────────┐   ┌────────▼────────┐
│  Task       │   │  Robot          │   │  Sensors        │
│  (task.py)  │   │  (robot/base.py)│   │  (sensors/)     │
│             │   │                 │   │                 │
│ Defines:    │   │ Defines:        │   │ Each sensor:    │
│ • scene_cfg │   │ • articulation  │   │ • spawns a prim │
│ • spawn pos │   │ • pre_step()    │   │ • provides OG   │
│ • rewards   │   │ • post_step()   │   │   nodes         │
│ • termination│  │ • DDS/ROS comms │   │ • self-throttles│
└─────────────┘   │ • joint_states  │   └─────────────────┘
                  │ • sensors list  │
                  └─────────────────┘
```

**Task** defines *what* is in the world (scene, objects, robot start position, optional rewards/termination). **Robot** defines *how* the robot behaves (articulation config, communication protocol, sensor loadout). **Sensors** define *how* to represent hardware in Isaac Sim and publish to ROS2. **The main loop** orchestrates them without knowing the specifics of any.

## Timing Model

The sim clock (`/clock`) is the sole time authority. All ROS2 nodes in the agent container run with `use_sim_time: true`. Regardless of wall-clock speed, the system advances in exact sim-time increments — from the perspective of all components, the environment runs in real time.

Two base frequencies drive everything:

| Layer | Frequency | Derivation |
|-------|-----------|-----------|
| **Physics** | 200 Hz | `dt = 1/200 = 5ms` per step |
| **Render / ROS2 base** | 50 Hz | Every 4th physics step |

The render fires the OmniGraph impulse, which advances `/clock` and triggers all sensor publishers. Sensors use OmniGraph gate nodes to subdivide from the 50Hz base:

| Component | Transport | Frequency | Gate step | Notes |
|-----------|-----------|-----------|-----------|-------|
| `/clock` | ROS2 OmniGraph | 50 Hz | — | Fires every impulse |
| `/joint_states` | ROS2 rclpy | 200 Hz | — | Every post_step (RSP consumes at 50Hz) |
| `/livox/lidar` | ROS2 OmniGraph | 10 Hz | 5 | Matches real Mid-360 hardware rate |
| Camera (RGB/depth/info) | ROS2 OmniGraph | 50 Hz | 1 | Real D435i is 30Hz; 50Hz in sim |
| `rt/lowstate` (DDS) | DDS | 200 Hz | — | Every post_step; Sonic needs ≥50Hz |
| `rt/secondary_imu` (DDS) | DDS | 200 Hz | — | Every post_step |
| `rt/lowcmd` (DDS) | DDS | ~50 Hz in | — | Subscription from Sonic policy |

Note: `IsaacSimulationGate` passes every Nth impulse (tick). Gate step values divide the 50Hz impulse rate.

DDS topics are decoupled from the render cadence — they publish every physics step. ROS2 OmniGraph topics can only publish on render steps, so their rates must be factors of 50Hz.

## Directory Structure

```
src/
  cli.py                          # Entry point: --task, --robot, --serve, --stream
  loop.py                         # Main sim loop (robot/sensor agnostic)
  scene/
    config.py                     # SceneConfig, RobotConfig, YAML loader
    loader.py                     # SceneLoader (legacy load command)
    sim_app.py                    # AppLauncher boot wrapper
    task.py                       # Task base class + load_task()
  robot/
    base.py                       # Robot ABC (joint_states, init, pre/post_step)
    g1/
      g1.py                       # G1Robot: DDS, ElasticBand, 29-DOF
      g1_cfg.py                   # ArticulationCfg, PD gains, joint mappings
      urdf/                       # main.urdf + meshes/
    g1d/
      g1d.py                      # G1DRobot (stub)
      g1d_cfg.py                  # G1-D config (wheels, lift)
  sensors/
    sensor.py                     # Sensor ABC + SensorMount dataclass
    mid360/
      mid360.py                   # Livox Mid-360 RTX lidar
      Mid360.json                 # Lidar profile
    d435i/
      d435i.py                    # Intel D435i RGB-D camera
  ros2/
    urdf.py                       # URDF kinematic chain parser (sensor mount derivation)
  unitree_bridge/                 # Vendored Unitree code (Apache-2.0)
tasks/
  pick_red_block.py               # Example task: warehouse + red cube
  open_cnc_door.py                # CNC machine shop task
```

## Usage

Run from inside the sim container:

```bash
# Full serve (physics + DDS + ROS2 sensors + WebRTC viewer)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  --task tasks.pick_red_block.PickRedBlock \
  --robot g1 \
  --serve --stream

# Load only (spawn scene + robot, no physics loop)
/workspace/isaaclab/isaaclab.sh -p -m cli \
  --task tasks.pick_red_block.PickRedBlock \
  --robot g1 \
  --stream
```

In the agent container:

```bash
# Navigation stack (RSP + rtabmap + nav2point + foxglove)
ros2 launch g1_navigation g1_nav.launch.py sim:=true

# Full agent (navigation + motion modes + LLM brain)
ros2 launch g1_agent_bringup g1_agent_sim.launch.py agent:=true
```

## How Concerns Compose

### Adding a new task

Create `tasks/my_task.py` with an `InteractiveSceneCfg` (defines objects, lights, ground) and a `Task` subclass (defines robot start position, optional rewards). Run with `--task tasks.my_task.MyTask`.

### Adding a new robot

Create `src/robot/myrobot/myrobot.py` subclassing `Robot`. Implement:
- `get_articulation_cfg()` — returns the ArticulationCfg (URDF path, actuators, init pose)
- `get_sensors()` — returns SensorMounts with URDF link names for auto-derived poses
- `start_comms()` / `stop_comms()` — robot-specific async communication
- `pre_step(dt)` — poll commands, write to articulation
- `post_step(step_count, physics_dt, sim_time)` — publish state

The main loop calls these without knowing what protocol the robot uses.

### Adding a new sensor

Create `src/sensors/mysensor/mysensor.py` subclassing `Sensor`. Implement:
- `spawn(parent_prim, translation, orientation)` — create the USD prim
- `get_omnigraph_nodes()` — return OmniGraph node specs (gate + publisher)

The robot declares where it mounts (URDF link names); the loop derives the pose and spawns it.

## Prerequisites

- Docker with [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- GPU (tested on RTX 6000 Ada)
- IsaacLab checked out at the **v2.1.1** branch inside `IsaacLab/`

## Container Setup

### Build the Docker images

#### IsaacLab ROS2 base image

```bash
cd IsaacLab
python docker/container.py build ros2
```

The first run prompts about X11 forwarding. On a headless / SSH host answer **N** (or set
`x11_forwarding_enabled = 0` in `docker/.container.cfg`).

#### Sim-platform overlay

```bash
cd ..   # back to simulation-platform/
docker build -t sim-platform .
```

The overlay adds CycloneDDS, `unitree_sdk2_python`, pyzmq, and backfills the missing
`isaaclab` core package from the base image. See `Dockerfile` for details.

### Run with Docker Compose

`docker-compose.yml` brings up the sim container and the g1-agent ROS2 container side-by-side on the host network.

```bash
docker compose up -d --build

# Useful variants
docker compose up -d sim                # sim only
docker compose exec agent bash          # shell into the agent
docker compose down                     # stop & remove both
```

### One-time setup inside the sim container

```bash
docker compose exec sim bash

# Install the simulation-platform package (editable)
/workspace/isaaclab/isaaclab.sh -p -m pip install --no-build-isolation -e /workareas/simulation-platform
```

Always use `/workspace/isaaclab/isaaclab.sh -p` to run Python inside the container (not the host-mounted `IsaacLab/isaaclab.sh`, which lacks the `_isaac_sim` symlink).

### One-time setup inside the agent container

```bash
docker compose exec agent bash
cd /ros2_ws && bash scripts/build_packages.sh
```

## Asset Conversion Utilities

All conversion commands run from `/workspace/isaaclab` inside the sim container.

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

Avoid `--make-instanceable` for complex GLB scenes — it splits meshes into separate `props/*.usd` files with broken absolute-path references.

## Viewing

| View | Address | Shows |
|---|---|---|
| **WebRTC** | `http://<host>:8211/streaming/webrtc-client` | Live sim viewport (requires `--stream`) |
| **Foxglove** | `ws://<host>:8765` (desktop app) | 3D: `/map`, `/tf`, `/livox/lidar`; Image: camera topics |

## Vendored Code

- `src/unitree_bridge/` — from Unitree's unitree_sim_isaaclab repo (Apache-2.0, see NOTICE)
- `IsaacLab/` — Git submodule pinned to v2.1.1
