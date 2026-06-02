# simulation-platform

Isaac Sim-based simulation platform for Unitree G1/G1-D humanoid robots. Provides a headless GPU-rendered environment with DDS and ZMQ interfaces for VLA agents, navigation stacks, and RL training.

## Architecture

```
Docker container (sim-platform image)
├── Isaac Sim 4.5 + Isaac Lab v2.1.1
├── CycloneDDS 0.10.x (Unitree SDK direct bindings)
├── simulation-platform modules (this repo's code, flat under src/)
└── unitree_bridge (vendored from Unitree, Apache-2.0)
```

Two CLI commands:
- `load --config <yaml> [--stream]` — Open a scene, optionally stream via WebRTC (port 49100 default, intended 8211)
- `serve --config <yaml>` — Load scene + spawn robot + run DDS/ZMQ bridge (main use case for agents)

## Package layout

Modules live flat under `src/` (no `simulation_platform/` package nesting) and import each
other by top-level name (`from scene.config import ...`, `from bridge.dds_zmq_bridge import ...`).
Runs are launched with `PYTHONPATH=src` and `-m cli`.

```
src/
├── cli.py              # Entry point. Pre-Kit arg parsing, then boots Kit, then runs command.
├── scene/
│   ├── config.py       # SceneConfig + RobotConfig dataclasses, YAML loader
│   ├── loader.py       # SceneLoader: resolve paths, open USD stage, spawn robot
│   └── sim_app.py      # create_launcher(): wraps AppLauncher with env vars
├── robot/
│   ├── g1.py           # run_g1_sim(): main loop — DDS/ZMQ pub/sub, sim.step(), AGV
│   └── g1d_cfg.py      # G1D_CFG, G1D_CANONICAL_JOINTS, wheel/lift constants
├── bridge/
│   ├── g1_constants.py # NUM_MOTORS=29, ports (6000/6001), topic names, joint enums
│   ├── dds_zmq_bridge.py # Serialization: lowstate_to_dict, dict_to_lowcmd
│   ├── sim_motion_bridge.py # TCP :9876 -> ZMQ cmd_vel (agent motion-mode path)
│   └── run_bridge.py   # Standalone bridge entry point
├── ros2/
│   ├── config.py       # ROS2 bridge config (odom/lidar/camera) from scene `extras.ros2`
│   └── bridge.py       # Isaac-native ROS2 pub: joint_states, GT odom, /tf, lidar, camera
├── utils/
│   └── retry.py        # Exponential backoff decorator
└── unitree_bridge/     # Vendored from Unitree (Apache-2.0): DDS wrappers, RL tasks, configs
```

## Key concepts

**Import ordering:** cli.py follows a strict pattern — stdlib + Kit-free imports first, parse args, boot Kit via AppLauncher, THEN import Kit-dependent modules (isaaclab, omni). This is required because Kit isn't available until AppLauncher runs.

**Canonical joint mapping:** The DDS IDL (LowState_/LowCmd_) has 29 motor slots. For G1-D, slots 0-11 are empty leg placeholders; slots 12-28 are waist/arms. For standard G1, all 29 slots map to real joints (legs + torso + arms). The `canonical_to_isaac` list translates wire-protocol indices to Isaac Lab's internal joint order.

**Dual interfaces:** DDS (via unitree_sdk2py) for ROS2-aware agents; ZMQ (port 6000 cmd PULL, 6001 state PUB) for non-ROS VLA clients. Both feed the same sim loop.

**AGV control (G1-D only):** Wheels and lift are NOT in motor_cmd. They use a separate DDS topic `rt/api/agv/request` with Move (vx, vy, vyaw) and HeightAdjust (normalized -1 to +1) commands.

**Dex3 hands:** Finger joints (indices 29-36 in Isaac Lab) are controlled via separate `rt/dex3/{left,right}/cmd` topics, not through motor_cmd.

## Config schema (configs/scenes/*.yaml)

```yaml
name: string
asset_path: string          # ${NUCLEUS}/..., http://, or /local/path
robot:
  usd_path: string
  cfg_path: "g1" | "g1d"   # selects ArticulationCfg
  prim_path: string
  translation: [x, y, z]
physics_dt: float           # default 1/60
rendering_dt: float         # default 1/30
headless: bool
livestream: 0 | 1 | 2      # 0=off, 2=WebRTC
device: "cuda:0"
```

## Vendored code

- `src/unitree_bridge/` — From Unitree's unitree_sim_isaaclab repo (Apache-2.0, see NOTICE). Contains DDS wrappers, action providers, RL task definitions, and robot configs.
- `IsaacLab/` — Git submodule pinned to v2.1.1.

## Running

Always use `/workspace/isaaclab/isaaclab.sh -p` inside the container (not the host-mounted `IsaacLab/isaaclab.sh`). The container's version has the `_isaac_sim` symlink.

```bash
# Install (editable, once)
/workspace/isaaclab/isaaclab.sh -p -m pip install --no-build-isolation -e /workareas/simulation-platform

# Serve G1 with DDS/ZMQ bridge (after the editable install above; or run with PYTHONPATH=src)
/workspace/isaaclab/isaaclab.sh -p -m cli serve --config configs/scenes/warehouse_g1.yaml
```

## Contributing

Strictly enforce putting all imports at canonical top level.
No try/except and if-based imports.
Use git commands when appropriate. For example, if asked to undo a change you just tested that didn't work and isn't committed, it is better to use a git command to undo the change than to go line by line removing your updates.