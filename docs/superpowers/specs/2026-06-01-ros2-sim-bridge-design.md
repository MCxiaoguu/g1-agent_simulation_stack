# ROS 2 Sim Bridge — Expose Isaac Sim G1 as ROS Devices for g1-agent

**Date:** 2026-06-01
**Status:** Design — pending review
**Author:** hanyanggu (with Claude)
**Reference research:** `docs/ros-bridge/references.md` (links, accessibility, paradigm digest)
**Relationship to prior specs:** Complements — does **not** supersede — the control-layer
work. The `2026-05-28-g1d-sim-bridge` AgvClient/6002 spec is a *separate,
deprioritized* layer; this spec deliberately does **not** use AgvClient.

---

## 1. Goal & Motivation

Make the Isaac Sim **standard G1** (29-DoF, the robot described by the agent's
`g1_29dof_with_hand_rev_1_0.urdf`) publish the same ROS 2 topics the `g1-agent`
ROS 2 Humble workspace consumes on the real robot, so the agent runs against the
sim **as if on hardware**, with only a swappable sim-bringup overlay changing on
the agent side.

Hard constraints (from the user):
- **ROS must not be baked into Isaac Lab or the core sim loop.** It lives in a new,
  optional, flag-gated `simulation_platform/ros2/` module plus the stock
  `isaacsim.ros2.bridge` extension. The only edit to `robot/g1.py` is a single hook
  call (+ a small lowstate fix, §3.2).
- **The sim runs a manual `sim.step()` loop, not gym `env.step()`** — ROS hooks that
  loop.
- **Faithful:** the sim publishes **raw sensors only**; the agent's own rtabmap
  produces odometry and the map.

---

## 2. Background: two planes

The agent ↔ robot interface is two independent planes. Only Plane B is new work.

```
 ┌─ Plane A — CONTROL (agent → robot), EXISTING ZMQ, ~unchanged ──────────────┐
 │ g1-agent nav ──{cmd:motion,lx,ly,rx,ry}/:9876 TCP──► lerobot_bridge (agent) │
 │   lerobot UnitreeG1 + GR00T/Holosoma policy: velocity → LowCmd_ joint targets│
 │   ──ZMQ PUSH :6000 (LowCmd_ JSON)──►  sim robot/g1.py  (applies, EXISTING)   │
 │   ◄─ZMQ PUB :6001 (lowstate JSON)──   sim robot/g1.py  (publishes, EXISTING) │
 │   ping → bridge {ok}, speak → bridge TTS  (terminate agent-side, NOT in sim) │
 └────────────────────────────────────────────────────────────────────────────┘
 ┌─ Plane B — PERCEPTION (robot → agent), NEW ROS 2 (this spec) ───────────────┐
 │ sim simulation_platform/ros2/  ── Isaac OmniGraph ROS2 publishers ──►        │
 │   /clock, /livox/lidar, /camera/.../{color,aligned_depth,camera_info},       │
 │   /joint_states  ──►  agent rtabmap (odom+map) + perception + nav            │
 └────────────────────────────────────────────────────────────────────────────┘
```

**Key facts established by reading lerobot + g1-agent (see `docs/ros-bridge/references.md`):**
- Velocity→walk happens **entirely on the agent side** inside lerobot's locomotion
  controller (Holosoma default, GR00T optional, both ONNX). The sim only ever
  receives `LowCmd_` and publishes `lowstate` — **no motion/velocity code in the sim.**
- `ping`/`speak` terminate in `lerobot_bridge.py`; they never reach the sim.
- The agent's full stack (`nav` + `motion` + `agent` brain) is now enabled
  (`g1_agent.launch.py` uncommented), so base motion is in scope — but still flows
  through Plane A unchanged.

---

## 3. Plane A — control plane (existing, one fix + the clock contract)

`robot/g1.py` already binds ZMQ **PULL :6000** (reads `LowCmd_` JSON
`{topic:"rt/lowcmd", data:{motor_cmd[29], left/right_hand_cmd[7]}}`) and **PUB :6001**
(publishes `lowstate` JSON). lerobot's `unitree_sdk2_socket.py` is the peer. No new
control code is required. Two items:

### 3.1 The `/clock` ↔ stepping relationship (design decision)
`/clock` does **not** drive sim stepping — the sim advances physics from its own
`sim.step()` loop; `/clock` is an *output*. Because Isaac Sim with RTX LiDAR +
cameras will likely run slower than real-time, and rtabmap syncs RGB/depth/LiDAR/TF
by timestamp, we adopt the standard Isaac+Nav2 setup:
- The sim **publishes `/clock`** (sim time) and stamps every sensor with **sim time**
  (`IsaacReadSimulationTime`).
- The agent runs with **`use_sim_time:=true`** (already wired globally via
  `SetParameter` in `g1_agent.launch.py`, with an UNTESTED note).
This keeps all timestamps coherent regardless of sim/real-time ratio. Fallback if it
misbehaves: revert `use_sim_time` to false + stamp sensors with system/wall time and
force the sim to real-time (more fragile; documented in the launch note).

### 3.2 Fix: dex3 hand-state in lowstate (otherwise the bridge hangs)
lerobot connects with `dex3=True`, so `UnitreeG1.connect()` waits up to 10 s for
**both** `left_hand_state` and `right_hand_state` in the `:6001` lowstate and raises
`TimeoutError` if absent. The current sim lowstate omits them. Fix in `g1.py` /
`bridge/dds_zmq_bridge.py`: include `left_hand_state` and `right_hand_state` (7 dicts
each, `{q,dq,tau_est}`) in the published lowstate JSON — populated from the G1 Dex3
finger joints if the USD has them (Isaac indices 29–36 per CLAUDE.md; note left/right
finger ordering differ), else zero-filled (presence alone satisfies `connect()`).
Alternative: run the bridge without `--dex3`. **Recommendation:** include the arrays.

---

## 4. Plane B — the new `simulation_platform/ros2/` module

In-process Isaac Sim ROS 2 via OmniGraph, flag-gated, decoupled from Isaac Lab core.

### 4.1 Module layout
```
src/simulation_platform/ros2/
├── __init__.py
├── bridge.py    # Ros2SensorBridge: orchestrates enable→prims→graph→tick→shutdown
├── graph.py     # og.Controller.edit specs: clock, joint_state, lidar, camera, TF
└── sensors.py   # create RTX LiDAR + camera prims on the robot; return render-product paths
```
`robot/g1.py` gains exactly one optional hook (§4.5). Optional future: a
`robot/interface.py` dataclass as a template — **deferred**; everything stays in
`g1.py` + `ros2/` for now.

### 4.2 Boot & extension enable (import ordering)
The `isaacsim.ros2.bridge` extension must be enabled **after** `AppLauncher` boots
and **before** importing `omni.graph.core` / the `ros2/` module. `run_g1_sim()`
already does its Kit-dependent imports after boot; we enable the extension there
(gated on the ros2 config flag) and then import `simulation_platform.ros2.bridge`.
This is the same Kit-deferred pattern `cli.py` already uses for `run_g1_sim`; it does
**not** introduce a fallback/try-except import (CLAUDE.md compliant). When the flag is
off, nothing ROS loads.

### 4.3 Sensor prims (net-new — the sim has none today)
The sim currently has only contact sensors + IMU quaternion. `sensors.py` adds, under
the robot prim, at mount poses matching the URDF:
- **RTX LiDAR** (Livox Mid-360 profile) at the `mid360_link` pose
  (`pelvis→mid360_link`, URDF xyz `0.0002835 0.00003 0.08618`, pitch `0.0401`).
  Created via `rep.create.render_product(lidar_prim, [1,1])`.
- **Camera** (D435i-like, RGB + depth) at the `d435_link` pose (URDF xyz
  `0.0576 0.0175 0.0999`, pitch `0.8308`), `enable_cameras=True` is already set in
  `sim_app.py`. Created via a `Camera`/render product for the helper nodes.

**These prim poses must equal the URDF `pelvis→sensor` transforms**, because the
agent's `robot_state_publisher` places `mid360_link`/`d435_link` from the URDF; if the
sim mounts a sensor elsewhere, its points/pixels land in the wrong place in the
agent's TF tree.

### 4.4 The OmniGraph ActionGraph
One ActionGraph built programmatically with `og.Controller.edit(...)` (headless;
node-type strings per Isaac Sim — verify against 4.5 in-container, see §11):

| Node | Role | Output |
|---|---|---|
| `omni.graph.action.OnImpulseEvent` | per-frame trigger (pulsed from the loop) | execOut |
| `isaacsim.ros2.bridge.ROS2Context` | DDS domain/context | context |
| `isaacsim.core.nodes.IsaacReadSimulationTime` | sim time source | simulationTime |
| `isaacsim.ros2.bridge.ROS2PublishClock` | `/clock` (every step) | rosgraph_msgs/Clock |
| `isaacsim.ros2.bridge.ROS2PublishJointState` | `/joint_states` (~50 Hz gate) | sensor_msgs/JointState |
| `isaacsim.ros2.bridge.ROS2RtxLidarHelper` (point_cloud) | `/livox/lidar` (10 Hz gate) | sensor_msgs/PointCloud2 |
| `isaacsim.ros2.bridge.ROS2CameraHelper` ×rgb,depth + CameraInfo | camera topics (~15–30 Hz gate) | Image/CameraInfo |
| `isaacsim.core.nodes.IsaacSimulationGate` (per sensor) | per-branch rate throttle | — |
| `isaacsim.ros2.bridge.ROS2PublishTransformTree` (camera only) | `d435_link→camera_color_optical_frame` static TF | tf2_msgs/TFMessage |

Wiring: `OnImpulseEvent.execOut → [gate →] publisher.execIn`;
`ROS2Context.context → publisher.context`;
`IsaacReadSimulationTime.simulationTime → publisher.timeStamp`;
render-product paths from `sensors.py` → lidar/camera helpers.

### 4.5 Manual-loop hook (the "no env.step" paradigm)
The graph runs only while the timeline plays — the existing loop already calls
`sim.reset()` (plays) before looping. Per iteration, after the existing
`sim.step()` / `sim.render()` / `robot.update(dt)`:
```python
if ros2 is not None:            # only when ros2 enabled
    ros2.tick()                 # og.Controller.set(OnImpulseEvent.enableImpulse, True)
```
Publish-only ⇒ **no `rclpy` node and no `spin_once` needed** (we subscribe to no ROS
topic; commands arrive via ZMQ). Per-sensor `IsaacSimulationGate.inputs:step` sets
rates relative to `physics_dt`. (Rendering currently happens every step; throttling
render for camera/LiDAR cost is a later optimization.)

### 4.6 Topic contract (what the sim publishes)
All stamped with **sim time**; agent consumes with `use_sim_time:=true`.

| Topic | Type | frame_id | Rate | Consumed by |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | — | every step | all agent nodes |
| `/livox/lidar` | `sensor_msgs/PointCloud2` | `mid360_link` | ~10 Hz | icp_odometry, rtabmap |
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` (`rgb8`) | `camera_color_optical_frame` | ~15–30 Hz | rtabmap, agent perception |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` (`16UC1`, registered to color) | `camera_color_optical_frame` | match color | rtabmap, pixel_to_pose |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | `camera_color_optical_frame` | match color | rtabmap, pixel_to_pose |
| `/joint_states` | `sensor_msgs/JointState` | — | ~50 Hz | robot_state_publisher → TF |

Sensor QoS = best-effort/keep-last (sensor-data profile).

### 4.7 TF ownership (the sim publishes almost none)
- `map→odom` and `odom→pelvis`: **rtabmap / icp_odometry (agent)** — sim must NOT publish.
- `pelvis→mid360_link`, `pelvis→d435_link`, body chain: **robot_state_publisher from
  the URDF (agent)**, fed by the sim's `/joint_states`. Sim must NOT publish these.
- `d435_link→camera_color_optical_frame` (optical rotation): the real realsense driver
  publishes this; since the sim **replaces** that driver, the sim **must** publish this
  one static TF (via `ROS2PublishTransformTree` or a static publisher in the sim
  bringup). **LiDAR needs no sim TF** (`mid360_link` already comes from the URDF, and
  the cloud is in `mid360_link`).

When `/joint_states` is published by the sim, the agent's `joint_state_publisher`
(the zero-publisher in `robot_state.launch.py`) must be disabled in the sim-bringup
overlay so it doesn't fight the sim's real joints.

---

## 5. Config schema
Add a `ros2` block under the existing `SceneConfig.extras` dict (no `config.py`
dataclass change needed — read `cfg.extras.get("ros2")` in `g1.py`):
```yaml
extras:
  ros2:
    enable: true
    domain_id: 0
    lidar:   { parent: "/World/Robot/<mount_link>", topic: "/livox/lidar", frame_id: "mid360_link", rate_hz: 10,
               translation: [0.0002835, 0.00003, 0.08618], rotation_pitch: 0.0401, config: "Livox_mid360" }
    camera:  { enable: true, topic_ns: "/camera/camera", frame_id: "camera_color_optical_frame",
               width: 640, height: 480, rate_hz: 30,
               translation: [0.0576, 0.0175, 0.0999], rotation_pitch: 0.8308 }
    joint_states: { topic: "/joint_states", rate_hz: 50 }
    clock: { topic: "/clock" }
```
v1a may set `camera.enable: false` to land LiDAR-only first (§8).

---

## 6. End-to-end data flow
```
sim physics ─ sim.step() ─► robot state
  └─ ros2.tick() ─► OmniGraph ─► /clock /livox/lidar /camera/* /joint_states ─DDS─►
agent: robot_state_publisher(+sim joints)=body TF; rtabmap(lidar+RGBD)=/rtabmap/odom + /map + map→odom→pelvis
agent: nav (dijkstra/nav2point) ─► {lx,ly,rx,ry} ─:9876─► lerobot_bridge
lerobot: GR00T/Holosoma(vel,lowstate)─►LowCmd_ ─ZMQ:6000─► sim g1.py applies ─► robot moves
sim g1.py ─lowstate ZMQ:6001─► lerobot (closes the control loop)
```

---

## 7. Agent-side changes (kept minimal, the "sim bringup overlay")
Already done in this work:
- `g1_agent.launch.py`: uncommented `motion_launch` + `agent_launch` (full stack).
- `g1_agent.launch.py`: global `SetParameter(use_sim_time=True)` with an UNTESTED note.

Remaining agent-side (small, overlay — out of scope to fully build here):
- A **sim-bringup overlay** that disables the real `livox`/`realsense` drivers and the
  zero `joint_state_publisher` (the sim provides those topics), and points lerobot's
  `--robot-ip` at the sim host. Conceptually the `sim_ros_device` package the user
  described; everything else in the agent is unchanged.

---

## 8. Scope
**In (this work):**
- New `simulation_platform/ros2/` module: `/clock`, `/livox/lidar` (RTX), camera
  RGB+depth+camera_info, `/joint_states`, camera optical static TF. Flag-gated, one
  `g1.py` hook.
- `g1.py`/`dds_zmq_bridge` lowstate fix: include `left/right_hand_state` (§3.2).
- `serve` config (`extras.ros2`) on a standard-G1 scene.
- In-container verification (§9).

**Staged delivery:**
- **v1a:** LiDAR + `/joint_states` + `/clock` (no TF) → validates the ROS2 bridge infra
  + icp_odometry.
- **v1b:** + camera (RGB/depth/camera_info) + optical TF → full rtabmap SLAM +
  perception + `pixel_to_pose` (the agent's full default scenario).

**Out (deferred, commented extension points):**
- Body IMU topic, `/cloud_obstacles` (octomap), GR00T-vs-Holosoma policy selection
  (agent side), full Nav2 (`nav2.yaml`, dormant), ROS sim-control services
  (reset/pause), `robot/interface.py` dataclass.

---

## 9. Testing & verification (in-container, real-sim gated)
1. **Bridge infra:** `serve` a standard-G1 scene with `extras.ros2.enable=true`;
   `ros2 topic list` shows `/clock`, `/livox/lidar`, `/joint_states`;
   `ros2 topic hz /livox/lidar` ≈ 10; `ros2 topic echo --once /livox/lidar` shows points;
   `ros2 topic echo --once /clock` advances.
2. **v1b camera:** the three `/camera/camera/...` topics present at expected rates;
   `ros2 run tf2_ros tf2_echo d435_link camera_color_optical_frame` resolves.
3. **SLAM closes:** run the agent stack against the sim → `/rtabmap/odom` and `/map`
   appear; `tf2_echo map pelvis` resolves; foxglove shows the map building.
4. **Control loop:** lerobot_bridge connects without the 10 s dex3 timeout (§3.2);
   activating `navigate_to_point` drives `LowCmd_` to the sim and the robot moves;
   odom tracks.
Follow `superpowers:verification-before-completion` — run these and capture output
before claiming done.

---

## 10. Risks & open questions
- **`use_sim_time=true` is UNTESTED** in this stack (noted in the launch file). First
  thing to check if SLAM/TF timing misbehaves.
- **Standard-G1 gait stability in sim** under Holosoma/GR00T is a policy/physics matter
  (repo notes G1-D walking works, standard-G1 walking "needs official SDK") — separate
  from the ROS bridge; nav can be developed with the robot driven by whatever the
  policy produces.
- **Camera optical-frame convention** must match the real realsense (z-forward); verify
  `pixel_to_pose` deprojection against a known target.
- **Render cost:** rendering every physics step for RTX LiDAR + camera may be slow;
  throttle render to sensor rate if needed.
- **Joint-name parity:** sim `/joint_states` names must match the agent URDF revolute
  joints; verify in-container (the moving waist joints affect sensor TF).

---

## 11. Version caveats
Platform is **Isaac Sim 4.5 / Isaac Lab v2.1.1**; tutorials referenced are 5.1. The
`isaacsim.ros2.bridge` extension name and OmniGraph node-type strings exist in 4.5 (the
`isaacsim.*` rename landed in 4.5) but **must be verified in-container** as the first
implementation step: `enable_extension("isaacsim.ros2.bridge")` resolves; the node-type
strings in §4.4 match; the standalone-workflow `og.Controller.edit` API is present. Base
image is `isaac-lab-ros2` (ROS 2 Humble already present); CycloneDDS is a separate build
for the Unitree SDK / ZMQ control plane.

---

## 12. Implementation constraints (from CLAUDE.md)
- All imports at canonical top level; Kit-dependent imports go in the post-boot section
  of `run_g1_sim` (existing pattern). No try/except or if-based fallback imports.
- The `ros2/` module is imported only after the extension is enabled (post-boot),
  consistent with the existing `cli.py → run_g1_sim` deferral.
- Keep `robot/g1.py`'s ROS footprint to the single `ros2.tick()` hook + the lowstate
  fix; all OmniGraph/ROS logic lives in `simulation_platform/ros2/`.
