# Assets

Scene files, robot URDFs/USDs, and props for the simulation platform.

In future, integrate with AWS S3 or Omniverse Nucleus for shared asset storage.

## Directory layout

```
assets/
├── robots/
│   └── g1_d_description/       # Unitree G1-D
│       ├── g1_d.urdf            # source URDF (from unitree_ros)
│       ├── g1_d.usd             # converted USD (run convert_urdf.py)
│       └── meshes/              # 72 STL mesh files
├── NFINITE-PUB_2035-FACTORY-LS-UN.glb   # example GLB scene
├── NFINITE-PUB_2035-FACTORY-LS-UN.usd   # converted USD
└── textures/                    # texture PNGs for the factory scene
```

## Scene config YAML reference

Scene configs live in `configs/scenes/`. The loader reads them via
`simulation_platform.scene.config.load_config()`.

### Minimal example

```yaml
name: my-scene
asset_path: "${NUCLEUS}/Environments/Simple_Warehouse/warehouse.usd"
headless: true
livestream: 2
device: "cuda:0"
```

### Full schema

```yaml
# Required
name: warehouse-g1d                  # human-readable scene name

# Scene asset (required)
asset_path: <string>                 # path to USD scene (see "Asset paths" below)

# Robot (optional — omit to load scene only)
robot:
  usd_path: <string>                # path to robot USD (see "Asset paths" below)
  prim_path: /World/Robot            # where to place the robot in the USD stage
  translation: [0.0, 0.0, 0.9]      # XYZ position in meters
  rotation: [1.0, 0.0, 0.0, 0.0]    # quaternion (w, x, y, z)

# Simulation parameters (all optional, defaults shown)
physics_dt: 0.016666                 # physics timestep (1/60 s)
rendering_dt: 0.033333               # render timestep (1/30 s)
device: "cuda:0"                     # GPU device
headless: true                       # false = open local window (needs DISPLAY)

# Streaming (optional)
livestream: 0                        # 0=off, 1=WebRTC public, 2=WebRTC private (LAN/Docker)
public_ip: "0.0.0.0"                # only used when livestream=1

# Orientation fix (optional)
up_axis_fix: false                   # set true for GLB-sourced scenes (Y-up → Z-up)

# Extra key-value pairs (optional, passed through for custom use)
extras: {}
```

## Asset paths

The `asset_path` and `robot.usd_path` fields accept four formats:

| Format | Example | Resolves to |
|---|---|---|
| `${NUCLEUS}/...` | `${NUCLEUS}/Environments/Simple_Warehouse/warehouse.usd` | NVIDIA S3 CDN (auto-cached) |
| `http://` or `https://` | `https://my-server.com/scene.usd` | direct HTTP fetch |
| `omniverse://` | `omniverse://my-nucleus/Assets/scene.usd` | Nucleus server |
| `/absolute/path` | `/workareas/simulation-platform/assets/robots/g1_d/g1_d.usd` | local file (`file://` prefix added automatically) |

### NVIDIA sample scenes (via `${NUCLEUS}`)

| Path suffix | Description |
|---|---|
| `/Environments/Simple_Warehouse/warehouse.usd` | Simple warehouse |
| `/Environments/Simple_Warehouse/full_warehouse.usd` | Full warehouse with props |
| `/Environments/Hospital/hospital.usd` | Hospital corridor |
| `/Environments/Grid/default_environment.usd` | Grid ground plane |
| `/Environments/Simple_Room/simple_room.usd` | Simple room |

### NVIDIA robot assets (via `${NUCLEUS}`)

| Path suffix | Description |
|---|---|
| `/IsaacLab/Robots/Unitree/G1/g1.usd` | Unitree G1 humanoid |
| `/IsaacLab/Robots/Unitree/G1/g1_minimal.usd` | G1 with fewer collision meshes |
| `/IsaacLab/Robots/Unitree/Go2/go2.usd` | Unitree Go2 quadruped |
| `/IsaacLab/Robots/Unitree/H1/h1.usd` | Unitree H1 humanoid |

## Example configs

### Scene only (no robot)

```yaml
name: warehouse
asset_path: "${NUCLEUS}/Environments/Simple_Warehouse/warehouse.usd"
headless: true
livestream: 2
device: "cuda:0"
```

### CDN scene + CDN robot

```yaml
name: warehouse-g1
asset_path: "${NUCLEUS}/Environments/Simple_Warehouse/warehouse.usd"
headless: true
livestream: 2
device: "cuda:0"
robot:
  usd_path: "${NUCLEUS}/IsaacLab/Robots/Unitree/G1/g1.usd"
  prim_path: /World/G1
  translation: [0.0, 0.0, 0.9]
```

### CDN scene + local robot (converted URDF)

```yaml
name: warehouse-g1d
asset_path: "${NUCLEUS}/Environments/Simple_Warehouse/warehouse.usd"
headless: true
livestream: 2
device: "cuda:0"
robot:
  usd_path: /workareas/simulation-platform/assets/robots/g1_d_description/g1_d.usd
  prim_path: /World/G1D
  translation: [0.0, 0.0, 0.9]
```

### Local scene + local robot

```yaml
name: custom-scene
asset_path: /workareas/simulation-platform/assets/my_scene.usd
headless: true
livestream: 2
device: "cuda:0"
up_axis_fix: true
robot:
  usd_path: /workareas/simulation-platform/assets/robots/g1_d_description/g1_d.usd
  prim_path: /World/G1D
  translation: [0.0, 0.0, 0.9]
```

## Converting assets

See the main [README.md](../README.md#5-convert-assets) for URDF→USD and GLB→USD conversion commands.
