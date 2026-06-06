"""G1 robot controller in Isaac Sim — GEAR-SONIC whole-body-control ROS 2 path.

This makes the sim a drop-in for "SONIC C++ deploy + robot hardware" as seen by the
unmodified g1-agent stack. The agent's MotionModeManager publishes high-level commands
on ControlPolicy/upper_body_pose; SONIC would normally turn those into 50Hz whole-body
motor commands. Here the sim consumes that same topic directly and publishes the robot
state SONIC would publish (G1Env/env_state_act), so the agent hooks to the sim exactly
as it hooks to the real SONIC deploy — no agent change.

Interface (std_msgs/ByteMultiArray + msgpack, see bridge/sonic_payload.py):
  SUB  ControlPolicy/upper_body_pose : navigate_cmd[vx,vy,wz], base_height_command, ...
  PUB  G1Env/env_state_act           : body_q[29], body_dq[29], base_quat, base_ang_vel, ...

Locomotion model: there is no 42M-param walking policy in the sim. navigate_cmd drives
the floating root velocity (the documented kinematic-glide shortcut already used by the
legacy cmd_vel path) — gravity off, joints hold their default pose, the lidar/odom move
so the agent's SLAM + nav close the loop. base_height_command glides the root height
(squat approximation). Faithful policy-walk with a 29-DoF actuated USD is a follow-up.

Sensors (clock / RTX lidar / camera / ground-truth odom + TF) are unchanged — they come
from Ros2SensorBridge (extras.ros2). /joint_states is NOT published here: the agent's
sonic_state_bridge reconstructs it from env_state_act.body_q (set extras.sonic
debug_joint_states: true to also publish it sim-side for standalone testing).
"""

from __future__ import annotations

import math
import os
import time
import traceback

import torch

from bridge.g1_constants import G1_29_JOINT_NAMES
from bridge.sonic_payload import BASE_HEIGHT_MAX, BASE_HEIGHT_MIN
from ros2.config import Ros2Config, SonicConfig


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def run_g1_sim(cfg, app) -> None:
    # Kit-dependent imports (require AppLauncher boot, done in cli.py before this import).
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    from isaaclab_assets.robots.unitree import G1_CFG
    from isaacsim.core.utils.extensions import enable_extension

    ros2_cfg = Ros2Config.from_extras(getattr(cfg, "extras", None))
    sonic_cfg = SonicConfig.from_extras(getattr(cfg, "extras", None))

    if not ros2_cfg.enable:
        raise RuntimeError(
            "SONIC bridge requires extras.ros2.enable: true (it is a ROS 2 interface). "
            "For the legacy ZMQ/DDS bridge set extras.bridge: zmq."
        )

    # rclpy + std_msgs only import once the bridge extension is enabled (and its humble
    # libs are on LD_LIBRARY_PATH — scripts/run_sim_serve.sh handles that).
    enable_extension("isaacsim.ros2.bridge")
    from ros2.bridge import Ros2SensorBridge
    from ros2.sonic_io import SonicBridge

    NUCLEUS_PREFIX = "${NUCLEUS}"

    def resolve_path(path: str) -> str:
        if path.startswith(NUCLEUS_PREFIX):
            return path.replace(NUCLEUS_PREFIX, ISAAC_NUCLEUS_DIR, 1)
        return path

    # -- SimulationContext --
    sim_cfg = SimulationCfg(dt=cfg.physics_dt, device=cfg.device)
    sim = SimulationContext(sim_cfg)

    if cfg.asset_path:
        scene_path = resolve_path(cfg.asset_path)
        print(f"[g1-sonic] Spawning scene: {scene_path}")
        scene_cfg = sim_utils.UsdFileCfg(usd_path=scene_path)
        scene_cfg.func("/World/Scene", scene_cfg)

    # -- Spawn robot (standard G1). SONIC is the humanoid whole-body path; G1-D's wheeled
    #    AGV stays on the legacy ZMQ bridge. --
    robot_cfg = G1_CFG.replace(prim_path=cfg.robot.prim_path if cfg.robot else "/World/Robot")
    robot_usd = resolve_path(cfg.robot.usd_path) if cfg.robot and cfg.robot.usd_path else None
    if robot_usd:
        robot_cfg.spawn.usd_path = robot_usd
    if cfg.robot and cfg.robot.translation:
        robot_cfg.init_state.pos = cfg.robot.translation
    if cfg.robot and getattr(cfg.robot, "rotation", None):
        robot_cfg.init_state.rot = cfg.robot.rotation  # (w, x, y, z)

    # Gravity off: the root is driven kinematically from navigate_cmd (no walking policy).
    robot_cfg.spawn.rigid_props.disable_gravity = True

    robot = Articulation(cfg=robot_cfg)
    sim.reset()
    robot.reset()
    # Fixed pose the joints hold while the root glides (no walking policy actuates them).
    # Target the captured default each step (not the measured pose, which would drift).
    hold_joint_pos = robot.data.joint_pos[:1].clone()
    hold_joint_vel = torch.zeros_like(robot.data.joint_vel[:1])
    sim_device = robot.data.root_pos_w.device
    print(f"[g1-sonic] Robot spawned with {robot.num_joints} joints (gravity off — kinematic glide)")

    # Construct the ROS 2 bridges guarded: Ros2SensorBridge calls rclpy.init(); if the
    # SonicBridge then fails, tear both down so the global rclpy context isn't leaked
    # (the main-loop finally only runs once both exist — mirror g1_zmq.py's ros2=None guard).
    ros2 = None
    sonic = None
    try:
        ros2 = Ros2SensorBridge(ros2_cfg, robot_cfg.prim_path, cfg.physics_dt)
        for _ in range(5):
            app.update()
        sonic = SonicBridge(sonic_cfg, domain_id=ros2_cfg.domain_id)
    except Exception:
        if sonic is not None:
            sonic.shutdown()
        if ros2 is not None:
            ros2.shutdown()
        raise
    print("[g1-sonic] ROS2 sensor bridge + SONIC io enabled")

    # Canonical (SONIC/agent) joint order -> Isaac Lab joint index. Names absent from the
    # sim USD (e.g. the 3 waist DoF if the USD has a single torso joint) map to None and are
    # reported as 0.0 in body_q — matching the legacy loop's "append zero waist" handling.
    isaac_joint_names = list(robot.joint_names)
    canonical_to_isaac: list[int | None] = [
        isaac_joint_names.index(name) if name in isaac_joint_names else None
        for name in G1_29_JOINT_NAMES
    ]
    n_mapped = sum(1 for i in canonical_to_isaac if i is not None)
    print(f"[g1-sonic] body_q mapping: {n_mapped}/29 SONIC joints present in USD")
    for ci, name in enumerate(G1_29_JOINT_NAMES):
        ii = canonical_to_isaac[ci]
        tag = f"isaac[{ii:2d}]" if ii is not None else "--   (0.0)"
        print(f"  body_q[{ci:2d}] {name:<28s} -> {tag}")

    # -- command + height state --
    latest_cmd_vel = [0.0, 0.0, 0.0]  # body-frame [vx, vy, wz] from navigate_cmd
    base_height_target = sonic_cfg.nominal_base_height
    spawn_z = float(robot.data.root_pos_w[0][2])
    last_cmd_wall = time.monotonic()
    seen_cmd_count = 0

    # -- loop rates (same scheme as the legacy loop) --
    dt = sim.get_physics_dt()
    extras = getattr(cfg, "extras", None) or {}
    _ros2_pub_hz = float(extras.get("ros2_publish_hz", 3.0))
    ros2_render_every = max(1, round((1.0 / cfg.physics_dt) / _ros2_pub_hz))
    state_pub_every = max(1, round((1.0 / cfg.physics_dt) / max(1.0, sonic_cfg.state_rate_hz)))
    _rtf_target = float(extras.get("real_time_factor", 1.0))

    rec_cam_dir = os.environ.get("REC_CAM_DIR") or None
    if rec_cam_dir:
        os.makedirs(rec_cam_dir, exist_ok=True)
        print(f"[g1-sonic] recording egocentric camera -> {rec_cam_dir}", flush=True)
    rec_spec_dir = os.environ.get("REC_SPECTATOR_DIR") or None
    if rec_spec_dir:
        os.makedirs(rec_spec_dir, exist_ok=True)
        print(f"[g1-sonic] recording spectator (3rd-person) camera -> {rec_spec_dir}", flush=True)

    step_count = 0
    loop_t0 = time.monotonic()
    print("[g1-sonic] Entering main loop (Ctrl+C to exit)")

    try:
        while app.is_running():
            if step_count and step_count % 240 == 0:
                _wall = time.monotonic() - loop_t0
                print(f"[g1-sonic] rtf={step_count * dt / _wall:.2f}x | step {step_count} | "
                      f"sim={step_count * dt:.1f}s wall={_wall:.1f}s | "
                      f"cmds={sonic.command_count} states={sonic.state_index}", flush=True)

            # --- Pump SONIC commands (non-blocking) ---
            cmd = sonic.poll()
            if cmd is not None and sonic.command_count != seen_cmd_count:
                seen_cmd_count = sonic.command_count
                last_cmd_wall = time.monotonic()
                nav = cmd.get("navigate_cmd")
                if isinstance(nav, (list, tuple)) and len(nav) >= 3:
                    latest_cmd_vel[0] = float(nav[0])
                    latest_cmd_vel[1] = float(nav[1])
                    latest_cmd_vel[2] = float(nav[2])
                bh = cmd.get("base_height_command")
                if bh is not None:
                    base_height_target = _clamp(float(bh), BASE_HEIGHT_MIN, BASE_HEIGHT_MAX)

            # Staleness watchdog — mirror SONIC's 1s ControlGoalMsg timeout: stop gliding.
            if (time.monotonic() - last_cmd_wall) > sonic_cfg.command_timeout_s:
                latest_cmd_vel[0] = latest_cmd_vel[1] = latest_cmd_vel[2] = 0.0

            # --- Kinematic root drive from navigate_cmd (+ base-height glide) ---
            cvx, cvy, cvyaw = latest_cmd_vel
            rq = robot.data.root_quat_w[0]
            qw, qx, qy, qz = float(rq[0]), float(rq[1]), float(rq[2]), float(rq[3])
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            vxw = cvx * math.cos(yaw) - cvy * math.sin(yaw)
            vyw = cvx * math.sin(yaw) + cvy * math.cos(yaw)
            target_z = spawn_z + (base_height_target - sonic_cfg.nominal_base_height)
            vzw = _clamp(sonic_cfg.base_height_kp * (target_z - float(robot.data.root_pos_w[0][2])), -0.5, 0.5)
            root_vel = torch.tensor([[vxw, vyw, vzw, 0.0, 0.0, cvyaw]], device=sim_device)
            robot.write_root_velocity_to_sim(root_vel)
            # Hold joints at the captured default pose (no walking policy actuates them).
            robot.set_joint_position_target(hold_joint_pos)
            robot.set_joint_velocity_target(hold_joint_vel)

            # --- Step sim ---
            robot.write_data_to_sim()
            sim.step(render=False)
            if step_count % ros2_render_every == 0:
                sim.render()
                ros2.tick()
                if rec_cam_dir and any(abs(v) > 1e-3 for v in latest_cmd_vel):
                    ros2.record_frame(rec_cam_dir)
                if rec_spec_dir:
                    ros2.record_spectator_frame(rec_spec_dir)
            robot.update(dt)

            # Decimate the heavy GPU->CPU state read + publish to the SONIC state rate.
            if (step_count % state_pub_every) != 0:
                step_count += 1
                if _rtf_target > 0:
                    lag = (loop_t0 + step_count * dt / _rtf_target) - time.monotonic()
                    if lag > 0:
                        time.sleep(lag)
                continue

            # --- Read state, remap to canonical SONIC order, publish env_state_act ---
            joint_pos = robot.data.joint_pos[0].cpu().tolist()
            joint_vel = robot.data.joint_vel[0].cpu().tolist()
            root_quat = robot.data.root_quat_w[0].cpu().tolist()
            ang_vel_b = robot.data.root_ang_vel_b[0].cpu().tolist()

            body_q = [0.0] * 29
            body_dq = [0.0] * 29
            for ci, ii in enumerate(canonical_to_isaac):
                if ii is not None:
                    body_q[ci] = joint_pos[ii]
                    body_dq[ci] = joint_vel[ii] if ii < len(joint_vel) else 0.0

            sim_time = float(sim.current_time)
            sonic.publish_state(
                ros_timestamp=sim_time,
                base_quat=root_quat if len(root_quat) == 4 else [1.0, 0.0, 0.0, 0.0],
                base_ang_vel=ang_vel_b[:3],
                body_q=body_q,
                body_dq=body_dq,
            )

            # Ground-truth odometry (root pose + commanded body twist) + odom->base TF.
            ros2.publish_odometry(
                robot.data.root_pos_w[0].cpu().tolist(),
                root_quat,
                (latest_cmd_vel[0], latest_cmd_vel[1]),
                latest_cmd_vel[2],
                sim_time,
            )

            # Optional: also publish /joint_states sim-side (standalone testing without the
            # agent's sonic_state_bridge). Faithful runs leave this off.
            if sonic_cfg.debug_joint_states:
                ros2.publish_joint_states(G1_29_JOINT_NAMES, body_q, body_dq, sim_time)

            if _rtf_target > 0:
                lag = (loop_t0 + (step_count + 1) * dt / _rtf_target) - time.monotonic()
                if lag > 0:
                    time.sleep(lag)

            step_count += 1
            if step_count <= 3 or step_count % 500 == 0:
                rp = robot.data.root_pos_w[0].cpu().tolist()
                print(f"[g1-sonic] step {step_count} | root_xyz=[{rp[0]:+.3f}, {rp[1]:+.3f}, "
                      f"{rp[2]:+.3f}] | cmd_vel={latest_cmd_vel} | base_h={base_height_target:.2f}")

    except KeyboardInterrupt:
        print("\n[g1-sonic] Shutting down")
    except Exception as e:
        print(f"\n[g1-sonic] CRASHED: {e}")
        traceback.print_exc()
    finally:
        if sonic is not None:
            sonic.shutdown()
        if ros2 is not None:
            ros2.shutdown()
        sim.stop()
