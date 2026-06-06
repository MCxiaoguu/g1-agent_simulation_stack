# SONIC "agent flails its limbs" — debug + fix + video

**TL;DR.** The flail is not a planner bug. It happens because the **real 42M-param SONIC
policy** (`g1_deploy_onnx_ref`) was run against a sim that is **not a faithful 29-DoF G1
robot**. The supported sim path is the **SONIC *impersonation* bridge** (the sim *is* SONIC;
the agent drives it over `ControlPolicy/upper_body_pose`). Switched to that path, brought the
robot up cross-container, and recorded it navigating the warehouse upright — **no flailing**.

Videos: `sonic_sim_chase_captioned.mp4` (3rd-person), `sonic_sim_egocentric.mp4` (robot cam).

---

## What was being run (and why it flails)

The friend's launch ran the **real SONIC C++ deploy** against the sim:

```
# sim:   serve --config configs/scenes/serve_g1_ros.yaml      (legacy DDS robot bridge)
# agent: run_sonic_agent.sh --sim  +  g1_deploy_onnx_ref ... --input-type ros2 --output-type ros2
```

`g1_deploy_onnx_ref` reads robot proprioception and writes 29 motor commands over **DDS
`rt/lowstate` / `rt/lowcmd`** (the `enp37s0f0` arg). `--input/output-type ros2` is only the
*agent-facing* command/state link (`ControlPolicy/upper_body_pose` / `G1Env/env_state_act`).
So the sim has to be a faithful Unitree-G1 robot. `serve_g1_ros.yaml` (legacy `src/robot/g1.py`)
is **not** — it is a kinematic-glide stand-in. Four compounding faults make a balance policy
diverge into flailing:

1. **DoF mismatch (fatal).** The sim's `g1.usd` is the **23-DoF** G1 (one `torso_joint`; arms
   end at `elbow_roll`; **no** waist roll/pitch, **no** wrist roll/pitch/yaw) + 14 Dex fingers.
   SONIC drives the **29-DoF** G1 (3 waist + 7-DoF arms incl. 3 wrist). The joints SONIC
   commands largely *don't exist*. No 29-DoF G1 USD/cfg exists here (Isaac ships only
   `G1_CFG`/`G1_MINIMAL_CFG` = 23-DoF; there is only a `g1_29dof_with_hand_rev_1_0.urdf`,
   not a sim-ready USD).
2. **Joint-order scramble.** The legacy DDS `rt/lowstate`/`rt/lowcmd` is in **Isaac-Lab order**
   (`0:L-hip-pitch, 1:R-hip-pitch, 2:torso, 3:L-hip-roll, ...`), not **Unitree order**
   (`0:L-hip-pitch, 1:L-hip-roll, 2:L-hip-yaw, 3:L-knee, ...`). Even matching joints get
   SONIC's command for the wrong DoF. (This is exactly Risk #4 in the design doc.)
3. **Kinematic base.** `extras.kinematic_base: true` + gravity off — the base can't fall or
   shift CoM, so a whole-body balance policy's feedback loop is open → it diverges.
4. **PD/IMU not faithful.** `rt/lowcmd` `kp/kd/tau` are ignored (only `q/dq` applied, with
   Isaac default gains); `rt/lowstate` IMU sets only the quaternion — **gyroscope/accelerometer
   stay 0**, so SONIC's `base_angular_velocity` observation is always zero.

A faithful "real policy in sim" (Path B) needs a 29-DoF actuated G1 USD + dynamic base +
`rt/lowcmd` PD (kp/kd/tau) + full IMU + sim-to-sim balance transfer. The design doc
(`docs/2026-06-01-sonic-integration-design.md`) calls this an explicit **follow-up, not needed**
for the agent loop.

## The fix (supported path): SONIC impersonation

Branch **`feat/sonic-wbc-bridge`**, config **`configs/scenes/serve_g1_sonic.yaml`**
(`extras.bridge: sonic`). The sim *is* SONIC + robot to the unmodified agent: it **subscribes**
`ControlPolicy/upper_body_pose` (navigate_cmd, base_height) and **publishes** `G1Env/env_state_act`
(`body_q[29]` mapped by name, base quat/ang-vel, ...). The root **glides** from `navigate_cmd`;
joints hold a fixed pose, so the robot **cannot flail**. Sensors (lidar/camera/odom/TF/clock)
are unchanged. Do **not** run `g1_deploy_onnx_ref` on this path — the sim replaces it.

### Verified (cross-container, agent → sim)
Driving the exact `upper_body_pose` payload the agent's `MotionModeManager` emits:
```
env_state_act msgs=725, base_quat=[0.707,0,0,0.707] (steady upright), odom moved=7.18m -> WALKED
```
i.e. command in → robot glides upright → state + odometry stream back. No flailing.

## Reproduce

```bash
# 1) Sim (impersonation). Adds a 3rd-person chase cam + egocentric capture when those env vars are set.
docker compose run -d --name sim-sonic \
  -e REC_SPECTATOR_DIR=/workareas/simulation-platform/_rec_spec \
  -e REC_CAM_DIR=/workareas/simulation-platform/_rec_ego \
  sim bash -lc 'bash scripts/run_sim_serve.sh --config configs/scenes/serve_g1_sonic_video.yaml'
#   (serve_g1_sonic.yaml = normal 3Hz render; serve_g1_sonic_video.yaml = 15Hz for smooth video)

# 2) Drive it like the agent (any container on ROS_DOMAIN_ID=0, fastrtps + /etc/fastdds_udp.xml):
python3 scripts/sonic_drive_demo.py          # scripted forward -> turn -> forward
python3 scripts/sonic_test_pub.py --vx 0.6 --duration 12   # or a single command

# 3) Encode the captured frames:
ffmpeg -y -framerate 15 -pattern_type glob -i '_rec_spec/*.png' -c:v libx264 -pix_fmt yuv420p chase.mp4
```

The full agent stack (`g1_agent_sim.launch.py`: motion_mode_manager + sonic_state_bridge + nav)
drives the same topics; `sonic_drive_demo.py` / `sonic_test_pub.py` stand in for the command
source so the demo needs no LLM key.

## New in this change
- `src/ros2/bridge.py` — optional **spectator (3rd-person chase) camera**, gated on
  `REC_SPECTATOR_DIR` (purely additive; off unless the env var is set).
- `src/robot/g1.py` — record the chase frame each render when `REC_SPECTATOR_DIR` is set.
- `configs/scenes/serve_g1_sonic_video.yaml` — 15 Hz render for smooth headless capture.
- `scripts/sonic_drive_demo.py` — scripted multi-phase navigate_cmd driver (50 Hz, no watchdog gaps).
