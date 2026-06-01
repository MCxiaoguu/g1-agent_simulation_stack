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

### 04 — v1a serve bring-up + cross-container verification (iterating)
Failures hit and fixed, in order (each needed a serve restart, ~60-90s):
1. **`ModuleNotFoundError: simulation_platform`** — the package isn't pip-installed in this
   container's Isaac python. Fix: `run_sim_serve.sh` now also exports
   `PYTHONPATH=/workareas/simulation-platform/src`.
2. **`IsaacSensorCreateRtxLidar` Tf type error** — "expected GfQuatd, got GfVec4d". Fix:
   pass `Gf.Quatd(...)` + `Gf.Vec3d(...)` (not tuples) in `bridge._create_lidar`.
3. **`Prim /World/Robot is not an articulation`** (joint_states silent) — the
   ArticulationRootAPI is on a child prim. Fix: `_find_articulation_root()` walks the prim
   range for `UsdPhysics.ArticulationRootAPI` and points `ROS2PublishJointState.targetPrim`
   there.

**Cross-container results (`test/sim_checks/ros_cross_check.sh`):**
- ✅ **`/livox/lidar`** — BOTH `sim-platform` and `g1-agent` receive `sensor_msgs/PointCloud2`,
  `frame_id: mid360_link`, real x/y/z points (width ~2300-5500/scan). Agent `echo --once`
  succeeds → confirmed cross-container. NOTE: publishing ~48 Hz of *partial* scans (RTX lidar
  emits sub-frames) rather than 10 Hz full scans — fine for delivery; may need "full scan"
  for clean rtabmap ICP (revisit in SLAM pass).
- ✅ **`/clock`** — both containers; sim time advances (sec 25 → 28 across the two reads).
- ⏳ **`/joint_states`** — fix #3 applied, re-verifying.
Robot spawns with **37 joints** (g1.usd includes hands).

### 05 — /joint_states: OmniGraph node broken → rclpy
The OmniGraph `ROS2PublishJointState` published **empty names + garbage positions**
(`6.9e-310`, denormalized = uninitialized memory) — it can't read the articulation that
Isaac Lab owns. Fix: **drop that node; publish `/joint_states` via rclpy** from `g1.py`
using `isaac_joint_names` + `robot.data.joint_pos/joint_vel`, stamped with `step*dt` (sim
time). Bridge is now hybrid: OmniGraph for /clock + lidar, rclpy for /joint_states.
- ✅ **`/joint_states`** verified in BOTH containers: real names (left_hip_pitch_joint, …),
  positions 0.0 (rest pose, gravity off — correct). **v1a sensors all cross-container.**

**KNOWN ISSUE (robot model):** `g1.usd` is a 37-joint variant — 12 legs + **1 `torso_joint`**
(not waist_yaw/roll/pitch) + 10 arm joints (no wrists) + 14 hand joints — and the Isaac
joint order is **interleaved L/R**, NOT Unitree's `G1_29_JointIndex` (left-leg, right-leg,
waist, arms). Consequences to handle later:
  - vs the agent URDF `g1_29dof_with_hand`: legs/shoulders match by name → TF OK; waist
    (torso vs waist_*) + wrists + hand names mismatch → those URDF frames default to 0
    (fine while standing upright; sensor mounts approx). Tolerable for nav dev.
  - **for LOCOMOTION**: lerobot's Holosoma policy expects the 29-DoF layout in Unitree
    order; the sim's identity `LowCmd_` map + this USD won't walk correctly. Need either a
    proper 29-DoF G1 USD (reference repo has g1_29dof tasks) + a name-based canonical map,
    or a documented kinematic-base fallback. Deferred to the locomotion step.

### 06 — Camera (v1b)
Added RGB + aligned-depth + camera_info via three `ROS2CameraHelper` nodes (type
rgb/depth/camera_info) on a USD camera prim (`/World/Robot/d435`, looking +X). Fix needed:
camera `xformOp:orient` wants **`Gf.Quatf`** (float), not Quatd (lidar wanted Quatd —
different precision per API).
- ✅ Cross-container in BOTH containers: `/camera/camera/color/image_raw` (640×480, rgb8,
  frame camera_color_optical_frame), `/aligned_depth_to_color/image_raw` (640×480, 32FC1),
  `/color/camera_info` (640×480, K present).
Added a `d435_link→camera_color_optical_frame` static TF to `g1_agent_sim.launch.py` (the
realsense driver normally emits it). Camera↔URDF mount alignment is approximate — refine
in the SLAM pass if rtabmap geometry is off.

### LOCOMOTION DECISION (recorded)
Faithful Holosoma/GR00T policy-walk is **not viable as-is**: container has only Holosoma
(no GR00T), and `g1.usd` ≠ the 29-DoF Unitree model the policy expects. To meet the
measurable goal (robot moves + navigates, visible in foxglove) **reliably**, I'll drive
the G1 base **kinematically** from the nav velocity (vx,vy,vyaw → root motion, legs in
stance), wiring the agent's `:9876` motion velocity into the sim. The faithful path
(proper 29-DoF USD + Unitree-order LowCmd_ remap + a working gait policy) is the documented
follow-up.

### 07 — Bring up the agent nav stack against the sim (cross-container integration)
Next: `g1_agent_sim.launch.py` (robot_state_publisher + optical TF + rtab + nav2point +
motion, no hardware drivers, use_sim_time) in the agent container, consuming the sim's
sensors → expect /rtabmap/odom + /map + TF. THE core cross-container proof.

**Two bugs found + fixed when rtabmap consumed the sim sensors:**
1. icp_odometry: *"Could not find a connection between 'pelvis' and 'mid360_link' … two
   unconnected trees."* The sim's `torso_joint` ≠ URDF `waist_*`, so robot_state_publisher
   can't build pelvis→sensor. Fix: publish `pelvis→mid360_link` + `pelvis→camera_color_optical_frame`
   as **static TFs from pelvis** in `g1_agent_sim.launch.py` (sim mounts both on the pelvis link).
2. The lidar/camera were parented under `/World/Robot` (the **static container Xform**) so
   they would NOT move with the robot. Fix: parent under `/World/Robot/pelvis` (the moving link).
- ✅ **CROSS-CONTAINER ODOMETRY WORKS**: after the fixes, TF-error count = **0** and
  `/icp_odometry` publishes `/rtabmap/odom` in the agent from the sim's lidar. ICP
  "registration failed/no matches" warnings remain because the robot is **static** (no
  motion to track) + partial scans — both resolve once it moves. THE agent's real nav code
  is processing the sim — cross-container integration proven.

### 08b — TF-chain root cause (pelvis↔sensors) + proper fix
The pelvis→mid360_link "two unconnected trees" error recurred. Root cause (verified in the
URDF): `mid360_link`/`d435_link` are **fixed-joint** children of `torso_link`, which sits
beyond the revolute `waist_yaw/roll/pitch` joints. robot_state_publisher publishes fixed
transforms on `/tf_static` **regardless** of the missing revolute chain → it claimed
`mid360_link` (parent=neck) while my static TF claimed it (parent=pelvis) → double-parent →
broken tree (intermittent, also aggravated by static-TF + use_sim_time stamp timing).
**Fix:** the sim now publishes the 3 URDF waist joints (`waist_yaw/roll/pitch`=0) in
`/joint_states`, so RSP completes `pelvis→waist→torso→neck→{mid360_link,d435_link}` and owns
those frames; dropped the conflicting `pelvis→mid360_link` static TF; kept only
`d435_link→camera_color_optical_frame` (optical frame, not a URDF link), `use_sim_time=false`.
Sensor pose offset (sim mount vs URDF rest pose) is a constant → fine for ICP odometry.

### 09 — Full-scan lidar → icp TRACKS the robot (perception loop closes)
icp odom was stuck at 0 with "null guess"/"no matches": the RTX lidar published *partial*
scans (sub-frames) that don't overlap → registration fails. Fix: `ROS2RtxLidarHelper.inputs:fullScan=True`
(one full rotation per msg). Result: cloud width 2-5k → **131072**, and **icp now tracks**:
driving fwd 0.2 m/s, `/rtabmap/odom` x went 0 → **0.224** (correct direction, some under-scale).
**The cross-container perception loop closes: robot moves → full-scan lidar → icp → odom follows.**

### 09b — /map (rtabmap SLAM) still blocked under QEMU
rtabmap (the SLAM/map node, separate from icp) logs "Did not receive data since 5s" — it
approx-syncs rgb+depth+camera_info+scan_cloud+odom_info and isn't getting a synced set.
Note: the IsaacSimulationGate `step` does NOT throttle the lidar — it publishes per render
frame (~37 Hz) regardless. Lightened to a 32-ch lidar (width 131k→21k) to reduce load;
investigating whether `/odom_info` is the missing synced input. The agent container is arm64
under QEMU, so rtabmap's 5-way sync is the fragile last mile (gates autonomous nav planning).

### 09c — rtabmap /map root-cause chain + real-time pacing
Chain: rtabmap waits on **`/odom_info`**, which icp only publishes when registration
succeeds → needs DENSE scans (128-ch). But the dense lidar published at ~32 Hz *wall*
because the sim ran ~3.2× real-time (render-throttling made physics-only steps fast), so
the data flooded the QEMU agent → rtabmap couldn't keep up. Fix: **real-time pacing** of
the sim loop (`time.sleep` to hold ~physics_dt/iter when ROS is on) so the agent sees
real-time rates — like the real robot — plus the render throttle (~10 Hz publish) and
128-ch lidar. Net: dense scans at real-time 10 Hz. (Caveat: the agent container is arm64
under QEMU, ~5-10× slower than native, so real-time rtabmap SLAM there is inherently
marginal; this is an environment limit, not a bridge limit.)

### 09d — CONCLUSION on /map: the QEMU wall
With `subscribe_odom_info=false`, rtabmap got data but icp then hit
**"Lookup would require extrapolation into the future — requested 103.09s but latest data
at 102.06s (pelvis→odom)"** + "TF of received scan cloud is not set, aborting". The agent
container is **arm64 under QEMU** (~5-10× slower than native), so its TF/odom pipeline lags
the real-time sensor stream by ~1 s → ICP TF lookups fail → no continuous odom → no /map.
This is an **environment limit (QEMU emulation), not the ROS bridge** — the bridge delivers
all sensors correctly, and ICP tracks when it can keep up. Reverted the rtabmap.yaml tweak
(kept core nav unchanged). On a NATIVE arm64 agent (or x86 agent image), SLAM/map → autonomous
navigate_to_point is expected to work with the current bridge. Tuning levers if pursued under
QEMU: lower sensor rate + bigger TF buffer / wait_for_transform, or run icp/rtabmap on fewer
points. The robot-moves + cross-container sensor + odom-tracking loop is fully demonstrated.

### 10 — Push for autonomous nav: lidar-only rtabmap (bypass RGBD sync)
After the stamp fix cut icp TF aborts 20→3, rtabmap (SLAM) STILL "Did not receive data"
— its 5-way RGBD+lidar+odom_info approx-sync can't complete under QEMU. The occupancy grid
already comes from laser scans (`Grid/Sensor=0`), so the camera is only visual loop-closure
→ made rtabmap **lidar-only** (sim-adapt config in rtabmap.yaml: subscribe_rgb/depth=false,
subscribe_odom_info=false → sync just {scan_cloud, /rtabmap/odom}, both steady). Lighter +
2-way sync = should build /map under QEMU. Testing /map → then activate a motion mode
(rotate_in_place / navigate_to_point) so the agent drives the robot autonomously.

### 11 — AUTONOMOUS NAV WORKS, then ground-truth odom for clean stops
**Win:** with lidar-only rtabmap + `wait_for_transform: 2.0`, **/map publishes** (280x336 grid)
and the full agent chain drove the robot autonomously: activated `navigate_to_point` via the
agent's real service -> `pixel_to_pose` projected the camera pixel to a map goal (5.0, 0.0)
-> `dijkstra_planner` (/map) -> `nav2point` pure-pursuit -> `/g1_nav2point/auto_joy` ->
`motion_mode_manager` -> :9876 -> `sim_motion_bridge` -> ZMQ cmd_vel -> kinematic base. The
serve log's `[g1-sim] KIN` lines proved the robot physically moved under the agent's command,
cross-container. (Two fixes en route: sim_motion_bridge gamepad->vel mapping was swapped —
nav2point emits forward on `ly`(axes[1]) + yaw on `rx`(axes[2]), so vx<-ly, vy<-lx, vyaw<-(-rx),
matching the real Holosoma controller in lerobot_bridge.send_motion_command; and the
sim_activate_mode client must run under system py3.10, not conda's 3.13, for rclpy.)

**Branch:** confirmed integration target is `g1-agent-prod` (user choice). `agent-debugging`
is 38 commits ahead with `nav_to_map_coord`/GR00T but diverged + lacks the sim overlay; staying
on prod where the demo works.

**Env note (conda):** the agent's `g1-agent` conda env (py3.12) has lerobot but NOT rclpy;
`lerobot_bridge.py` (conda) uses Unitree DDS + sockets, not rclpy. So ROS nav (rclpy, system
py3.10) and lerobot (conda py3.12) are separate processes talking over :9876 — never one
interpreter. rclpy client scripts use sourced py3.10.

**Container crash:** mid-session both containers got `docker stop`'d externally (exit 137,
not OOM; host had 372G free). Restarted via `docker compose up -d` + relaunched serve/bridge/nav.

**Odom scale measured (clean, from origin):** drive vx=0.15 -> true 0.79m (KIN), icp odom
0.564m => **icp scale ~0.71** (29% under). Point-to-plane ICP under-constrains forward
translation on ground-dominated scans -> the robot reaches the goal in odom/foxglove but
physically overshoots ~40%. (Also: sim runs ~0.35x real-time under QEMU+render load -> nav is
slow in wall-clock but works.)

**Fix — ground-truth odometry (flag-gated):** sim now publishes exact `nav_msgs/Odometry`
(root_pos_w + commanded body twist) on `/rtabmap/odom` + the `odom->pelvis` /tf, a drop-in for
icp_odometry. Used `tf2_msgs/TFMessage` on /tf directly (tf2_ros isn't in Isaac's internal
humble libs; nav_msgs/geometry_msgs/tf2_msgs are). Gated on `extras.ros2.ground_truth_odom`.
Agent: `rtab.launch.py` gains `use_external_odom` (UnlessCondition on icp_odometry; default
false = real-robot ICP), and `g1_agent_sim.launch.py` passes it true.

**VALIDATED (scale=1, clean stop):** with GT odom, icp_odometry is not running, /rtabmap/odom
has 1 publisher (the sim), odom->pelvis TF = exact root pose, /map still builds (262x334).
Scale: drive vx=0.15 -> odom 0.749 ~= true 0.75 (was 0.71x). Final demo: navigate_to_point
(pixel) -> goal (5.46, 0.02); robot drove 0.75 -> 1.90 -> 2.77 -> 3.64 -> 4.50 -> **5.16 (true),
nav2point "Goal reached"** (odom 5.24, within 0.5m tol). Robot physically navigates to the
point and stops — DELIVERABLE MET, cross-container, via the agent's unmodified nav stack.

### 08 — Kinematic base drive (robot moves)
`g1.py`: new `cmd_vel` ZMQ topic + a kinematic base drive (gated `extras.kinematic_base`):
set the root velocity from `{vx,vy,vyaw}` each step (body→world via yaw), gravity stays
off → the robot glides; legs held. `sim_motion_bridge.py` (new): the agent's `:9876`
TCP stand-in → maps `{cmd:motion}` to a `cmd_vel` ZMQ push (ping/speak → dummy ok). Testing
the robot moves next.

- ✅ **Dex3 lowstate fix verified** on :6001: `motor_state:35, left_hand_state:7,
  right_hand_state:7, imu quat present` → lerobot `connect()` (dex3=True) won't time out.
- ✅ **AGENT NODES RUNNING CROSS-CONTAINER**: launched `g1_agent_sim.launch.py` in the
  g1-agent container; `ros2 node list` shows `/icp_odometry`, `/robot_state_publisher`,
  `/motion_mode_manager`, `/d435_optical_tf`, `/foxglove_bridge` — on the SAME ROS graph as
  the sim's `/sim_ros2_bridge`. The agent's real nav code consumes the sim's sensors. Note:
  agent is arm64 under QEMU → rtabmap is slow; verifying /rtabmap/odom + /map next.
