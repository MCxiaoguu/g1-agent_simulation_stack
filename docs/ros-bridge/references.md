# ROS 2 Sim Bridge — Reference Links & Research Digest

**Date:** 2026-06-01
**Status:** Research / pre-design (brainstorming in progress)
**Scope:** Expose the Isaac Sim G1 / G1-D as ROS 2 devices so the `g1-agent`
(`~/g1-agent/src`) runs against the sim exactly as it does on the real robot,
**without** baking ROS into the Isaac Lab / Isaac Sim core.

> This doc is the link index + condensed research digest the work started from.
> The actionable design lives in `docs/superpowers/specs/` (forthcoming). The
> low-level control parity (arms + AGV base) is a *separate, complementary*
> layer already specced in `docs/superpowers/specs/2026-05-28-g1d-sim-bridge-design.md`.

---

## Decisions locked (updated 2026-06-01)

Supersedes the earlier G1-D / AgvClient framing below where they conflict.

- **Target robot = standard G1** (29-DoF, matches the agent's
  `g1_29dof_with_hand_rev_1_0.urdf`). **G1-D is deprioritized.**
- **Faithful:** sim publishes RAW sensors only; the agent's own rtabmap produces
  `/rtabmap/odom` + `/map` (zero agent nav edits).
- **v1 sensors:** RTX **LiDAR** → `/livox/lidar` (`mid360_link`, ~10 Hz) +
  `/clock` + `/joint_states` + static sensor `/tf`. Camera RGB-D + full IMU are
  commented extension points.
- **Two code locations only:** (1) a NEW `src/simulation_platform/ros2/` folder
  for the Isaac OmniGraph sensor publishers (Plane 1); (2) everything else — the
  command/motion plane — stays in `src/simulation_platform/robot/g1.py`.
- **Motion/command plane = ZMQ inside `g1.py`, protocol identical to what the
  agent sends:** `{cmd:motion,lx,ly,rx,ry}` → drive base; `{cmd:ping}` →
  `{ok:true}` (auto); `{cmd:speak,text}` → `{ok:true}` (dummy). Existing lowcmd
  PULL `:6000` / state PUB `:6001` stay for lerobot/VLA. **No AgvClient, no
  separate `sim_bridge`.**
- **Agent stays almost identical:** the only swap is a `sim_ros_device` package
  (ZMQ bridge client + sim sensor bringup with `use_sim_time`) replacing the
  livox/realsense drivers.
- **Deferred:** an optional robot-interface dataclass in `robot/` as a template —
  for now everything lives in `g1.py`.
- **Open:** how `{cmd:motion}` velocity moves a *legged* G1 base in v1 (kinematic
  base drive vs locomotion policy vs no-op stub).

---

## 0. The goal in one paragraph

The g1-agent is a **ROS 2 (Humble) workspace**. On the real robot, its "bottom
layer" is a set of hardware drivers (Livox LiDAR, RealSense RGB-D, joint-state /
robot-state publishers) plus a motion-command socket. The plan ("**two
entrances: ROS integration for agent, gymnasium for VLA**") is to have **Isaac
Sim publish the same ROS 2 topics those drivers would**, so only the *bottom
layer* of the agent changes (swap the real driver launch for a "sim driver"
launch — a minor, coexisting change on the agent side). ROS 2 must stay a
**bridge layer on top of** the sim (an optional, flag-gated module + the stock
`isaacsim.ros2.bridge` extension), never woven into Isaac Lab or our core sim
loop. Critically, our sim runs a **manual `sim.step()` loop, not gym
`env.step()`** — so the ROS integration must hook the manual loop.

---

## 1. Link accessibility report

You asked to be told which links I could not reach. Summary:

| Link | Reachable? | Notes |
| --- | --- | --- |
| All 14 `docs.isaacsim.omniverse.nvidia.com/5.1.0/…` tutorial + install pages | ✅ Yes | Fully fetched and digested (see §3.2). |
| `github.com/isaac-sim/IsaacSim-ros_workspaces` | ✅ Mostly | README + dir tree fetched; raw *file contents* not served via fetch (reconstructed from README + NVIDIA docs). |
| `github.com/isaac-sim/IsaacSimZMQ` | ✅ Yes | README/architecture fetched. |
| `github.com/unitreerobotics/unitree_sim_isaaclab` | ✅ Yes | README fetched + cross-checked against our vendored `src/unitree_bridge`. |
| `github.com/isaac-sim/IsaacLab/discussions/187` | ⚠️ Partial | GitHub Discussions are JS-rendered; fetch returns an abridged view. Reconstructed via web search. **Note:** the thread's real title is *"How to publishing Camera & RtxLiDAR data in new framework?"* — the "success paradigm" is (a) the `LD_LIBRARY_PATH` fix ("the bug") + (b) "use OmniGraph ROS2 nodes, not slow Python publishers." The concrete manual-loop mechanics come from NVIDIA's standalone ROS2 tutorial, not the discussion prose. |
| `aws-samples/…/omniverse-nucleus/README.md` | ⚠️ Thin | Page is JS-rendered and returned little; Nucleus facts sourced from NVIDIA Isaac Sim docs instead (see §3.5). |
| `docs.docker.com/compose/` | ⚠️ Thin | JS landing page; Compose/DDS specifics synthesized from Docker semantics + ROS2-in-Docker references (see §3.6). |
| `drive.google.com/file/d/1aFl4eHqwTYbVyvolINrCiQl6KO9hmRSa/view` (Physical.ai GLB) | ❌ **No** | **Auth required** (HTTP 403; redirects to Google sign-in). Visible filename: `NFINITE-PUB_2035-FACTORY-LS-UN.glb` (a factory-scene GLB). To use it we need a logged-in Google account or an authenticated Drive tool — I cannot pull it headlessly. |

**Bottom line:** the only hard-blocked link is the **Google Drive GLB** (needs
auth). The "thin" ones (AWS Nucleus, Docker Compose) are reachable but their
content is JS-gated, so I sourced the facts from authoritative alternates.

---

## 2. Categorized link index

### 2.1 Core "ROS in the sim" paradigm
- **Isaac Sim ROS 2 workspaces (official):** https://github.com/isaac-sim/IsaacSim-ros_workspaces — prebuilt `humble_ws` / `jazzy_ws` colcon workspaces, `isaac_ros2_messages` (custom srv), example nodes, and `dockerfiles/` that rebuild ROS 2 against Python 3.11.
- **IsaacLab Discussion #187:** https://github.com/isaac-sim/IsaacLab/discussions/187 — the `LD_LIBRARY_PATH` fix + "publish sensors via OmniGraph, not Python" guidance.
- **IsaacLab Discussion #187 (referenced again):** same URL as above (listed twice in the source doc).

### 2.2 Isaac Sim 5.1 ROS 2 tutorials (the implementation cookbook)
- Install ROS: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html
- Camera (graph): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_camera.html
- Camera publishing (RGB): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_camera_publishing.html
- Depth publishing (anchor): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_camera_publishing.html#publish-depth-images
- RTX LiDAR: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_rtx_lidar.html
- Generic publisher/subscriber: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_generic_publisher_subscriber.html
- Generic server/client: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_generic_server_client.html
- Custom message (Python): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_custom_message_python.html
- Custom OmniGraph node (Python): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_custom_omnigraph_node_python.html
- Navigation (Nav2): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_navigation.html
- Manipulation (joint cmd/state): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_manipulation.html
- RL controller (H1 humanoid — closest template): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_rl_controller.html
- Simulation control (ROS2 reset/pause/step services): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_simulation_control.html
- Troubleshooting: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/troubleshooting.html
- (Implied, **not in the source list but the key one**) ROS 2 Bridge in Standalone Workflow — the verbatim `og.Controller.edit` headless recipe. 5.0: https://docs.isaacsim.omniverse.nvidia.com/5.0.0/ros2_tutorials/tutorial_ros2_python.html — **verify the 5.1 path `…/5.1.0/ros2_tutorials/tutorial_ros2_python.html` in-container.**

### 2.3 Asset storage
- Omniverse Nucleus on AWS (CDK): https://github.com/aws-samples/nvidia-omniverse-modular-solution-with-aws-cdk/blob/main/docs/omniverse-nucleus/README.md
- Physical.ai GLB asset (factory scene): https://drive.google.com/file/d/1aFl4eHqwTYbVyvolINrCiQl6KO9hmRSa/view — **auth-gated**, see §1.

### 2.4 Non-ROS streaming reference
- Isaac Sim ZMQ bridge: https://github.com/isaac-sim/IsaacSimZMQ — ZeroMQ + protobuf SIL bridge (Kit extension, C++/CUDA camera streaming). Comparison point for our existing ZMQ bridge.

### 2.5 Multi-container wiring
- Docker Compose: https://docs.docker.com/compose/ — wiring the sim container ↔ agent container over a shared DDS network.

### 2.6 Unitree fork
- `unitree_sim_isaaclab`: (search) https://github.com/unitreerobotics/unitree_sim_isaaclab — what Unitree changed vs upstream Isaac Lab (see §3.4).

### 2.7 Debugging tutorials (also listed in the doc body)
- ROS2 RL controller / Simulation control / Troubleshooting — see §2.2.

---

## 3. Condensed research synthesis

### 3.1 The "success paradigm" — ROS 2 with a manual `sim.step()` loop
Authoritative pattern (NVIDIA standalone `clock.py` example + standalone ROS2
tutorial; corroborated by #187):

1. **Boot order** (matches our `cli.py` Kit-first rule): `SimulationApp(...)` →
   `enable_extension("isaacsim.ros2.bridge")` → **then** `import rclpy` /
   `import omni.graph.core`. `rclpy` is only importable *after* the bridge
   extension loads (it puts the internal ROS 2 libs on the path).
2. **Build one OmniGraph ActionGraph** with `og.Controller.edit(...)` containing
   ROS 2 nodes (clock, joint state, TF, camera/lidar helpers, …), triggered by
   **`omni.graph.action.OnImpulseEvent`** (the standalone substitute for
   `OnPlaybackTick`).
3. **In the manual loop**, after physics advances:
   ```python
   # ... apply commands, then:
   sim.step()                 # advance physics (our existing call)
   robot.update(dt)           # refresh Isaac Lab state (existing)
   # --- ROS tick (only when --ros enabled) ---
   og.Controller.set(og.Controller.attribute(
       "/ActionGraph/OnImpulseEvent.state:enableImpulse"), True)  # fire publishers
   rclpy.spin_once(node, timeout_sec=0.0)                         # service rclpy cbs (non-blocking)
   ```
4. **Must `sim.play()` / `sim.reset()` before the loop** or OmniGraph ROS 2 nodes
   emit nothing (they only run while the timeline is "playing").
5. **Publish `/clock`** (`ROS2PublishClock` ← `IsaacReadSimulationTime`) and run
   every agent-side node with `use_sim_time:=true`.
6. **Threading:** inline `spin_once` (simplest, deterministic, no locks — fits
   our single-owner loop) **or** a daemon `threading.Thread(target=rclpy.spin,…)`
   (needs locking around shared state). Recommend inline.
7. **Decoupling:** keep all of the above in an optional `simulation_platform/ros2/`
   module, gated by a `--ros` flag / config field. The core `g1.py` loop exposes
   a hook; ROS imports + OmniGraph wiring never touch Isaac Lab core.

### 3.2 OmniGraph ROS 2 node catalog (all creatable in headless Python)
| Node type | Publishes / role | Default topic |
| --- | --- | --- |
| `isaacsim.ros2.bridge.ROS2Context` | DDS domain/context | — |
| `isaacsim.core.nodes.IsaacReadSimulationTime` | sim time source | — |
| `omni.graph.action.OnImpulseEvent` | per-frame trigger (standalone) | — |
| `isaacsim.core.nodes.IsaacSimulationGate` | throttle every N steps | — |
| `ROS2PublishClock` | `rosgraph_msgs/Clock` | `/clock` |
| `ROS2PublishJointState` | `sensor_msgs/JointState` | `/joint_states` |
| `ROS2SubscribeJointState` → `IsaacArticulationController` | apply joint cmd | `/joint_command` |
| `ROS2PublishTransformTree` / `ROS2PublishRawTransformTree` | `tf2_msgs/TFMessage` | `/tf` |
| `ROS2PublishOdometry` | `nav_msgs/Odometry` | `/odom` |
| `ROS2CameraHelper` (+ `ROS2CameraInfoHelper`) | RGB / depth / camera_info / pointcloud | per-config |
| `ROS2RtxLidarHelper` | `sensor_msgs/LaserScan` or `PointCloud2` | `scan` / `point_cloud` |
| `Isaac Read IMU Node` → `ROS2PublishImu` | `sensor_msgs/Imu` | per-config |
| `ROS2GenericPublisher/Subscriber`, `ROS2ServiceServer/Client` | arbitrary msg/srv | user-defined |

Camera/depth/lidar can also be published via the Replicator writer API
(`rep.writers.get(<rendervar> + "ROS2Publish<Type>")`) — useful headless. Depth
uses the **`DistanceToImagePlane`** render var.

### 3.3 Agent ROS 2 contract — what the sim must satisfy
(Full table in the research transcript; the load-bearing items:)

**Sim must PUBLISH (agent subscribes):**
- `/livox/lidar` — `sensor_msgs/PointCloud2`, frame `mid360_link`, ~10 Hz (Livox Mid-360). Feeds rtabmap ICP odometry + SLAM + octomap.
- `/camera/camera/color/image_raw` — `sensor_msgs/Image` RGB, ~30 Hz.
- `/camera/camera/aligned_depth_to_color/image_raw` — `sensor_msgs/Image` depth (16UC1/32FC1), ~30 Hz.
- `/camera/camera/color/camera_info` — `sensor_msgs/CameraInfo`.
- `/joint_states` — `sensor_msgs/JointState` with **URDF joint names** from `g1-agent/src/g1_navigation/urdf/g1_29dof_with_hand_rev_1_0.urdf` (agent runs its own `robot_state_publisher` → TF tree).
- `/clock` if `use_sim_time`.
- Static TFs for sensor frames (`pelvis`→`mid360_link`, `pelvis`→`d435_link`) — i.e. whatever the real `livox_*` / `realsense_*` launches provided.

**Important boundary:** `map`→`odom`→`pelvis` and `/map` are produced by the
agent's own **rtabmap** SLAM from the sensors — *not* by the robot. So the
faithful "as if real" path is: **sim publishes raw sensors only; the agent's
existing rtabmap/nav stack runs unchanged.** (A ground-truth shortcut — sim
injects `/rtabmap/odom` + `/map` directly — is possible but couples the sim to
mid-stack topics; this is an open design choice, see §4.)

**Sim must CONSUME (agent publishes):**
- Motion commands: the agent's `motion_mode_manager` streams velocity as JSON
  over a **TCP socket (default `127.0.0.1:9876`)** at ~20 Hz:
  `{"cmd":"motion","lx":..,"ly":..,"rx":..,"ry":0.0}`. `bridge_host`/`bridge_port`
  are configurable. This maps directly onto the **existing 6002 `AgvClient.Move(vx,vy,vyaw)`**
  RPC from the 2026-05-28 spec (lx→vx, ly→vy, rx→vyaw). The agent side is a minor
  config/adapter change (out of scope for now per user).
- Services the agent expects the platform to serve: `/pixel_to_pose/project_pixel`
  and `/motion_mode_manager/activate_mode` are **agent-internal** nodes — the sim
  does not implement these; it only needs to provide the camera/depth/TF they consume.

### 3.4 Unitree's fork = pure Unitree-SDK DDS, **no ROS 2**
`unitree_sim_isaaclab` mirrors the real robot's **Unitree-SDK DDS topics over
CycloneDDS** (`LowState_`/`LowCmd_`, hand/motor cmds, `pyzmq` for images) — **zero
`rclpy`**. Verified against our vendored `src/unitree_bridge` (30 `unitree_sdk2py`
refs, 0 ROS2 imports; the `std_msgs`/`geometry_msgs` there are Unitree's
IDL-generated types, not ROS). **Implication:** our control plane stays
Unitree-DDS/ZMQ; the ROS 2 layer is a **new, additive** perception/nav interface
for the agent, coexisting with (not replacing) the control plane.

### 3.5 Nucleus (asset hosting)
USD asset server; assets via `omniverse://host/...`. Containerized Isaac Sim
points at a Nucleus via the **`OMNI_SERVER`** env var (or `asset_root/default`).
Maps onto our config's `asset_path` `${NUCLEUS}/...` convention.

### 3.6 Two-container DDS wiring (sim ⇄ agent)
ROS 2 discovery uses **multicast UDP** that Docker's default bridge network does
**not** forward. Path of least resistance on one host: **`network_mode: host` +
`ipc: host` + matching `ROS_DOMAIN_ID` + matching `RMW_IMPLEMENTATION`** on both
services. Isaac's bridge defaults to **FastDDS** (`rmw_fastrtps_cpp`); for
cross-container/host use force **UDP** via a `fastdds.xml` +
`FASTRTPS_DEFAULT_PROFILES_FILE`, or use CycloneDDS on both ends. OWEN_NOTES
confirms the agent ↔ sim two-container ZMQ-over-docker-network setup already
exists; ROS 2 rides alongside it.

---

## 4. Open design questions (resolve next, before the spec)
1. **SLAM boundary / fidelity:** faithful (sim = raw sensors only, agent's
   rtabmap unchanged) vs ground-truth (sim injects `/rtabmap/odom` + `/map`).
2. **v1 sensor scope:** LiDAR-only first (ICP odom + nav MVP) vs LiDAR + RGB-D
   together (needed for `pixel_to_pose` click-to-navigate + visual SLAM).
3. **LiDAR model:** RTX LiDAR (GPU ray-trace, Livox-like profile → `PointCloud2`)
   vs Isaac Lab `RayCaster` (mesh raycast, lighter). Sensors do **not** exist in
   the sim today (only contact sensors + IMU quaternion) — one must be added.
4. **Motion return path:** confirm nav velocity → existing 6002 `AgvClient`
   (recommended) vs a dedicated `:9876` JSON endpoint in the sim container.
5. **In-process vs external bridge:** strong recommendation = **in-process
   OmniGraph in the sim container**, flag-gated, separate module (per #187,
   Python sensor publishing is too slow). External-process is the alternative if
   hard process isolation is required.

---

## 5. Version caveat (must verify in-container)
Our platform is **Isaac Sim 4.5 / Isaac Lab v2.1.1**; the tutorials above are
**5.1.0**. The `isaacsim.ros2.bridge` extension name + the OmniGraph node types
exist in 4.5 (the `isaacsim.*` namespace rename landed in 4.5), so the paradigm
applies — **but** confirm in-container: (a) `enable_extension("isaacsim.ros2.bridge")`
resolves; (b) node type strings match; (c) the standalone-workflow tutorial path
for our version. Base image is `isaac-lab-ros2`, so ROS 2 (Humble) is already
present in the image; CycloneDDS is a separate source build for the Unitree SDK.

---

## 6. Provenance
Compiled 2026-06-01 from five parallel research agents (Isaac ROS workspaces +
#187; Isaac Sim 5.1 ROS2 tutorials; ZMQ/Nucleus/Compose/Unitree-fork; g1-agent
ROS contract; simulation-platform internals) plus the prior
`2026-05-28-g1d-sim-bridge` spec/plan. Full agent transcripts are in this
session's history.
