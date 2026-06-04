"""G1/G1-D robot controller in Isaac Sim — SimulationContext + Articulation.

LEGACY ZMQ/DDS bridge. This is the pre-SONIC command path (Unitree DDS rt/lowcmd +
rt/lowstate, ZMQ :6000/:6001, and the cmd_vel kinematic-drive shim). It remains the
path for G1-D (AGV wheels/lift) and any non-ROS VLA/lerobot client. The SONIC
whole-body-control path lives in robot/g1.py (ROS 2 ByteMultiArray only); `cli serve`
selects between them via `extras.bridge` ("sonic" default, "zmq" -> this module).

Publishes state on both DDS and ZMQ from the main loop. Consumes:
  - rt/lowcmd       : joint position/velocity targets (waist + arms)
  - rt/api/agv/request : G1-D chassis (Move) and lift (HeightAdjust) — wheels
                         and LZ_mt/LZ_it joints are *not* in motor_cmd on real
                         hardware, they go through AgvClient RPC.

For G1-D the canonical motor_cmd layout matches Unitree's official
G1DJointIndex enum (most slots are empty placeholders). Isaac Lab permutes
joints internally; we translate via a canonical→isaac index map.
"""

from __future__ import annotations

import json
import math
import os
import time

import torch
import zmq

from unitree_sdk2py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from bridge.dds_zmq_bridge import dict_to_lowcmd, lowstate_to_dict
from bridge.g1_constants import (
    LOWCMD_PORT,
    LOWSTATE_PORT,
    NUM_MOTORS,
    build_hand_state,
    kAgvMaxAngularVel,
    kAgvMaxColumnVel,
    kAgvMaxLinearVel,
    kApiIdAgvHeightAdjust,
    kApiIdAgvMove,
    kTopicAgvRequest,
    kTopicLowCommand,
    kTopicLowState,
)


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def _parse_agv_request(api_id: int, parameter: str, agv_state: list[float]) -> None:
    """Decode an AGV Request_ payload into agv_state = [vx, vy, vyaw, vz_mps].

    Move JSON: {"vx": float, "vy": float, "vyaw": float}
        - vy is accepted but ignored (G1-D AGV is differential drive only).
        - vx clamped to ±kAgvMaxLinearVel, vyaw clamped to ±kAgvMaxAngularVel.

    HeightAdjust JSON: {"data": float in [-1, 1]}
        - Per Unitree spec: column velocity = data * 0.0765 m/s.
        - We store the resulting m/s into agv_state[3].
    """
    try:
        params = json.loads(parameter) if parameter else {}
    except json.JSONDecodeError:
        return
    if api_id == kApiIdAgvMove:
        agv_state[0] = _clamp(float(params.get("vx", 0.0)), -kAgvMaxLinearVel, kAgvMaxLinearVel)
        agv_state[1] = float(params.get("vy", 0.0))  # ignored downstream
        agv_state[2] = _clamp(float(params.get("vyaw", 0.0)), -kAgvMaxAngularVel, kAgvMaxAngularVel)
    elif api_id == kApiIdAgvHeightAdjust:
        normalized = _clamp(float(params.get("data", 0.0)), -1.0, 1.0)
        agv_state[3] = normalized * kAgvMaxColumnVel


def run_g1_sim(cfg, app) -> None:
    # Kit-dependent imports (require AppLauncher boot above)
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    from isaacsim.core.utils.prims import get_prim_at_path
    from isaaclab_assets.robots.unitree import G1_CFG
    from pxr import UsdPhysics
    from robot.g1d_cfg import (
        G1D_CANONICAL_JOINTS,
        G1D_CFG,
        G1D_LIFT_JOINTS,
        G1D_WHEEL_BASE,
        G1D_WHEEL_JOINT_LEFT,
        G1D_WHEEL_JOINT_RIGHT,
        G1D_WHEEL_RADIUS,
    )
    from isaacsim.core.utils.extensions import enable_extension

    from ros2.config import Ros2Config

    ros2_cfg = Ros2Config.from_extras(getattr(cfg, "extras", None))
    ros2 = None
    kinematic_base = bool((getattr(cfg, "extras", None) or {}).get("kinematic_base", False))
    if ros2_cfg.enable:
        enable_extension("isaacsim.ros2.bridge")
        from ros2.bridge import Ros2SensorBridge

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
        print(f"[g1-sim] Spawning scene: {scene_path}")
        scene_cfg = sim_utils.UsdFileCfg(usd_path=scene_path)
        scene_cfg.func("/World/Scene", scene_cfg)

    # -- Spawn robot --
    # Each entry: (ArticulationCfg, canonical_joint_names_or_None, has_agv)
    # canonical_joint_names is the wire-protocol slot list (None per slot means
    # "skip"). has_agv enables wheels/lift control via rt/api/agv/request.
    ROBOT_CFGS = {
        "g1": (G1_CFG, None, False),
        "g1d": (G1D_CFG, G1D_CANONICAL_JOINTS, True),
    }

    def load_robot_cfg(cfg_path: str):
        if cfg_path in ROBOT_CFGS:
            return ROBOT_CFGS[cfg_path]
        raise ValueError(f"Unknown robot cfg: {cfg_path}. Available: {list(ROBOT_CFGS)}")

    robot_usd = resolve_path(cfg.robot.usd_path) if cfg.robot and cfg.robot.usd_path else None
    robot_cfg_name = cfg.robot.cfg_path if cfg.robot and cfg.robot.cfg_path else "g1"
    base_cfg, canonical_joints, has_agv = load_robot_cfg(robot_cfg_name)
    robot_cfg = base_cfg.replace(prim_path=cfg.robot.prim_path if cfg.robot else "/World/Robot")

    if robot_usd:
        robot_cfg.spawn.usd_path = robot_usd
    if cfg.robot and cfg.robot.translation:
        robot_cfg.init_state.pos = cfg.robot.translation
    if cfg.robot and getattr(cfg.robot, "rotation", None):
        robot_cfg.init_state.rot = cfg.robot.rotation  # (w,x,y,z); serve must apply it too

    robot_cfg.spawn.rigid_props.disable_gravity = True

    print(f"[g1-sim] Using robot config: {robot_cfg_name}")

    robot = Articulation(cfg=robot_cfg)

    sim.reset()
    robot.reset()
    gravity_enabled = False
    print(f"[g1-sim] Robot spawned with {robot.num_joints} joints (gravity off until first cmd)")

    if ros2_cfg.enable:
        ros2 = Ros2SensorBridge(ros2_cfg, robot_cfg.prim_path, cfg.physics_dt)
        for _ in range(5):
            app.update()
        print("[g1-sim] ROS2 sensor bridge enabled")

    # Build canonical -> Isaac Lab index map. Wire protocol uses canonical[i]
    # (per Unitree's enum); Isaac Lab internally permutes joints. None entries
    # in canonical_joints are skipped (placeholders for absent motors).
    isaac_joint_names = robot.joint_names
    if canonical_joints is None:
        canonical_joints = list(isaac_joint_names)
    canonical_to_isaac: list[int | None] = [
        isaac_joint_names.index(name) if name else None
        for name in canonical_joints
    ]
    print(f"[g1-sim] Canonical motor_cmd slots ({len(canonical_joints)}):")
    for ci, name in enumerate(canonical_joints):
        ii = canonical_to_isaac[ci]
        if ii is None:
            print(f"  canonical[{ci:2d}] -> --      (empty)")
        else:
            print(f"  canonical[{ci:2d}] -> isaac[{ii:2d}]  {name}")

    # AGV joint indices (G1-D only). On real hardware wheels & lift are driven
    # by AgvClient, not motor_cmd; in sim we keep that separation by funneling
    # them through a different DDS topic.
    wheel_left_idx = wheel_right_idx = None
    lift_idxs: list[int] = []
    lift_pos_target: list[float] = []
    if has_agv:
        wheel_left_idx = isaac_joint_names.index(G1D_WHEEL_JOINT_LEFT)
        wheel_right_idx = isaac_joint_names.index(G1D_WHEEL_JOINT_RIGHT)
        lift_idxs = [isaac_joint_names.index(n) for n in G1D_LIFT_JOINTS]
        # Lift pos target integrates vz over time. Don't follow gravity-induced
        # sag of the current joint_pos — that would defeat the lift PD.
        lift_pos_target = [float(robot.data.joint_pos[0][li]) for li in lift_idxs]
        print(f"[g1-sim] AGV: wheels=[L={wheel_left_idx}, R={wheel_right_idx}] "
              f"lift={lift_idxs} | r={G1D_WHEEL_RADIUS}m, base={G1D_WHEEL_BASE}m")

    # -- DDS --
    ChannelFactoryInitialize(1)
    crc = CRC()

    state_pub = ChannelPublisher("rt/lowstate", LowState_)
    state_pub.Init()

    latest_cmd: list[LowCmd_ | None] = [None]
    latest_agv: list[float] = [0.0, 0.0, 0.0, 0.0]  # vx, vy, vyaw, vz
    latest_cmd_vel: list[float] = [0.0, 0.0, 0.0]  # vx, vy, vyaw (kinematic base drive)

    def on_cmd(msg: LowCmd_):
        if crc.Crc(msg) != msg.crc:
            return
        latest_cmd[0] = msg

    cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
    cmd_sub.Init(on_cmd, 32)

    def on_agv_request(req: Request_):
        _parse_agv_request(req.header.identity.api_id, req.parameter, latest_agv)

    agv_sub = None
    if has_agv:
        agv_sub = ChannelSubscriber(kTopicAgvRequest, Request_)
        agv_sub.Init(on_agv_request, 32)
        print(f"[g1-sim] DDS AGV channel ready ({kTopicAgvRequest} sub)")

    low_state = unitree_hg_msg_dds__LowState_()
    print("[g1-sim] DDS channels ready (rt/lowstate pub, rt/lowcmd sub)")

    # -- ZMQ -- (in-process bridge for VLA clients)
    zmq_ctx = zmq.Context()
    zmq_state_pub = zmq_ctx.socket(zmq.PUB)
    zmq_state_pub.bind(f"tcp://0.0.0.0:{LOWSTATE_PORT}")
    zmq_cmd_pull = zmq_ctx.socket(zmq.PULL)
    zmq_cmd_pull.bind(f"tcp://0.0.0.0:{LOWCMD_PORT}")
    print(f"[g1-sim] ZMQ ready (state PUB :{LOWSTATE_PORT}, cmd PULL :{LOWCMD_PORT})")

    # -- Main loop --
    print("[g1-sim] Entering main loop (Ctrl+C to exit)")
    dt = sim.get_physics_dt()
    # The sensor publish rate follows sim.render() (the OmniGraph gate does NOT throttle it),
    # so throttle render+publish to ~10 Hz when ROS is on — dense lidar at a low rate lets the
    # agent's rtabmap keep up under QEMU while staying dense enough for ICP.
    _ros2_pub_hz = float((getattr(cfg, "extras", None) or {}).get("ros2_publish_hz", 3.0))
    ros2_render_every = max(1, round((1.0 / cfg.physics_dt) / _ros2_pub_hz))
    # State read (.cpu() GPU syncs) + joint_states/odom/TF/DDS/ZMQ ran every physics step
    # (120 Hz), each stalling the GPU pipeline -> the loop was pinned ~0.35x real-time. Decimate
    # that publishing to state_publish_hz (default 40 Hz, ample for the agent's SLAM + control)
    # so the loop can reach the 1x real-time cap. Physics + command + kinematic drive stay 120 Hz.
    _state_pub_hz = float((getattr(cfg, "extras", None) or {}).get("state_publish_hz", 40.0))
    state_pub_every = max(1, round((1.0 / cfg.physics_dt) / _state_pub_hz))
    # Real-time pacing target. 1.0 = lock to wall-clock (default; keeps the closed-loop agent and
    # the QEMU rtabmap in sync). >1 runs faster than real-time (spends the spare GPU/CPU, but the
    # sensors then outrun the agent — use only for non-agent / data-gen runs). <=0 = uncapped.
    _rtf_target = float((getattr(cfg, "extras", None) or {}).get("real_time_factor", 1.0))
    step_count = 0
    zmq_recv_count = 0
    apply_count = 0
    agv_recv_count = 0
    loop_t0 = time.monotonic()

    # Egocentric camera capture (headless video): set REC_CAM_DIR to a dir; each rendered
    # frame is grabbed sim-side from the camera render product (no ROS/QoS) and written there.
    rec_cam_dir = os.environ.get("REC_CAM_DIR") or None
    if rec_cam_dir:
        os.makedirs(rec_cam_dir, exist_ok=True)
        print(f"[g1-sim] recording egocentric camera -> {rec_cam_dir}", flush=True)

    try:
        while app.is_running():
            # Real-time factor log (every 240 physics steps, independent of the publish gate)
            # so the sim's actual speed is visible. rtf = sim-time / wall-time; ~1.0 = real-time.
            if step_count and step_count % 240 == 0:
                _wall = time.monotonic() - loop_t0
                print(f"[g1-sim] rtf={step_count * dt / _wall:.2f}x | step {step_count} | "
                      f"sim={step_count * dt:.1f}s wall={_wall:.1f}s", flush=True)
            # --- Read ZMQ commands (dispatch by topic) ---
            try:
                payload = zmq_cmd_pull.recv(flags=zmq.NOBLOCK)
                msg_dict = json.loads(payload.decode("utf-8"))
                topic = msg_dict.get("topic", kTopicLowCommand)
                data = msg_dict.get("data", {})
                if topic == kTopicLowCommand:
                    cmd = dict_to_lowcmd(data)
                    cmd.crc = crc.Crc(cmd)
                    latest_cmd[0] = cmd
                    zmq_recv_count += 1
                    if zmq_recv_count <= 5 or zmq_recv_count % 200 == 0:
                        print(f"[g1-sim] ZMQ lowcmd #{zmq_recv_count}")
                elif topic == kTopicAgvRequest and has_agv:
                    _parse_agv_request(int(data.get("api_id", 0)),
                                       data.get("parameter", "") or json.dumps(data),
                                       latest_agv)
                    agv_recv_count += 1
                    if agv_recv_count <= 5 or agv_recv_count % 50 == 0:
                        print(f"[g1-sim] ZMQ agv #{agv_recv_count} | "
                              f"vx={latest_agv[0]:+.2f} vy={latest_agv[1]:+.2f} "
                              f"vyaw={latest_agv[2]:+.2f} vz={latest_agv[3]:+.3f}")
                elif topic == "cmd_vel":
                    latest_cmd_vel[0] = float(data.get("vx", 0.0))
                    latest_cmd_vel[1] = float(data.get("vy", 0.0))
                    latest_cmd_vel[2] = float(data.get("vyaw", 0.0))
            except zmq.Again:
                pass
            except Exception as e:
                if step_count <= 5:
                    print(f"[g1-sim] ZMQ parse error: {e}")

            # --- Build joint targets ---
            # Start from current state so untouched joints hold their pose.
            pos_isaac = robot.data.joint_pos[0].clone()
            vel_isaac = torch.zeros_like(pos_isaac)
            sent_targets = False

            cmd = latest_cmd[0]
            if cmd is not None:
                latest_cmd[0] = None
                if not gravity_enabled:
                    prim = get_prim_at_path(robot_cfg.prim_path)
                    for link in prim.GetChildren():
                        if UsdPhysics.RigidBodyAPI(link):
                            link.GetAttribute("physxRigidBody:disableGravity").Set(False)
                    gravity_enabled = True
                    print("[g1-sim] Gravity enabled — first command received")
                n = min(NUM_MOTORS, len(canonical_to_isaac))
                for ci in range(n):
                    ii = canonical_to_isaac[ci]
                    if ii is None:
                        continue
                    pos_isaac[ii] = float(cmd.motor_cmd[ci].q)
                    vel_isaac[ii] = float(cmd.motor_cmd[ci].dq)
                sent_targets = True
                apply_count += 1
                if apply_count <= 3 or apply_count % 200 == 0:
                    print(f"[g1-sim] APPLY lowcmd #{apply_count}")

            # Apply AGV: differential drive + lift, every step (continuous control).
            if has_agv:
                vx, _vy, vyaw, vz = latest_agv
                # Differential drive. Joint axes (URDF):
                #   left  wheel axis = (0,-1,0)  -> positive joint vel rolls body -X
                #   right wheel axis = (0,+1,0)  -> positive joint vel rolls body +X
                # So forward motion needs wL < 0, wR > 0. We flip wL's sign.
                wL = -(vx - vyaw * G1D_WHEEL_BASE / 2.0) / G1D_WHEEL_RADIUS
                wR =  (vx + vyaw * G1D_WHEEL_BASE / 2.0) / G1D_WHEEL_RADIUS
                vel_isaac[wheel_left_idx] = wL
                vel_isaac[wheel_right_idx] = wR
                # Lift: integrate desired pos so the PD has a real target (the
                # body's weight would otherwise drag pos target down with sag).
                for k, li in enumerate(lift_idxs):
                    lift_pos_target[k] = max(0.0, min(0.21, lift_pos_target[k] + vz * dt))
                    pos_isaac[li] = lift_pos_target[k]
                    vel_isaac[li] = vz
                sent_targets = True
                if (vx != 0.0 or vyaw != 0.0 or vz != 0.0) and step_count % 100 == 0:
                    actual_wL = float(robot.data.joint_vel[0][wheel_left_idx])
                    actual_wR = float(robot.data.joint_vel[0][wheel_right_idx])
                    actual_lift = float(robot.data.joint_vel[0][lift_idxs[0]]) if lift_idxs else 0.0
                    tau_wL = float(robot.data.applied_torque[0][wheel_left_idx]) if robot.data.applied_torque is not None else 0.0
                    tau_wR = float(robot.data.applied_torque[0][wheel_right_idx]) if robot.data.applied_torque is not None else 0.0
                    print(f"[g1-sim] AGV | want: wL={wL:+.2f} wR={wR:+.2f} vz={vz:+.3f} | "
                          f"actual: wL={actual_wL:+.2f} wR={actual_wR:+.2f} lift={actual_lift:+.3f} | "
                          f"tau: wL={tau_wL:+.2f} wR={tau_wR:+.2f}")

            # Kinematic base drive (standard G1, no walking policy): set the root velocity
            # from the commanded body velocity each step (gravity stays off, so the robot
            # glides). icp_odometry tracks the motion from the moving lidar. Documented sim
            # shortcut — faithful policy-walk is a follow-up needing the 29-DoF USD.
            if kinematic_base:
                cvx, cvy, cvyaw = latest_cmd_vel
                rq = robot.data.root_quat_w[0]
                qw, qx, qy, qz = float(rq[0]), float(rq[1]), float(rq[2]), float(rq[3])
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                vxw = cvx * math.cos(yaw) - cvy * math.sin(yaw)
                vyw = cvx * math.sin(yaw) + cvy * math.cos(yaw)
                root_vel = torch.tensor([[vxw, vyw, 0.0, 0.0, 0.0, cvyaw]], device=pos_isaac.device)
                robot.write_root_velocity_to_sim(root_vel)
                sent_targets = True  # hold joints at their current pose
                if (cvx or cvy or cvyaw) and step_count % 100 == 0:
                    rp = robot.data.root_pos_w[0]
                    print(f"[g1-sim] KIN | cmd=({cvx:+.2f},{cvy:+.2f},{cvyaw:+.2f}) "
                          f"xy=({float(rp[0]):+.2f},{float(rp[1]):+.2f}) yaw={yaw:+.2f}")

            if sent_targets:
                robot.set_joint_position_target(pos_isaac.unsqueeze(0))
                robot.set_joint_velocity_target(vel_isaac.unsqueeze(0))

            # --- Step sim ---
            robot.write_data_to_sim()
            # render=False: step PHYSICS only. SimulationContext.step() defaults to render=True,
            # which was rendering the full warehouse every physics step (120 Hz) -> the real
            # ~0.3x bottleneck. Rendering is done explicitly below only at the sensor rate.
            sim.step(render=False)
            if ros2 is None or step_count % ros2_render_every == 0:
                sim.render()
                if ros2 is not None:
                    ros2.tick()
                    # Only capture frames while the robot is actually moving, so the video is
                    # the walk, not the idle startup. (latest_cmd_vel = body [vx, vy, vyaw].)
                    if rec_cam_dir and any(abs(v) > 1e-3 for v in latest_cmd_vel):
                        ros2.record_frame(rec_cam_dir)
            robot.update(dt)

            # Decimate the heavy per-step work — state read (.cpu() GPU syncs) + joint_states/
            # odom/TF/DDS/ZMQ — to state_pub_every. This is what frees the loop to reach the 1x
            # cap; physics, command application and the kinematic drive above still run 120 Hz.
            if (step_count % state_pub_every) != 0:
                step_count += 1
                if ros2_cfg.enable and _rtf_target > 0:
                    lag = (loop_t0 + step_count * dt / _rtf_target) - time.monotonic()
                    if lag > 0:
                        time.sleep(lag)
                continue

            # --- Read state ---
            joint_pos = robot.data.joint_pos[0].cpu().tolist()
            joint_vel = robot.data.joint_vel[0].cpu().tolist()
            joint_torque = (
                robot.data.applied_torque[0].cpu().tolist()
                if hasattr(robot.data, "applied_torque") and robot.data.applied_torque is not None
                else [0.0] * robot.num_joints
            )
            root_quat = robot.data.root_quat_w[0].cpu().tolist()

            if ros2 is not None:
                # Append the URDF waist joints (=0) the sim's g1.usd lacks (it has a single
                # torso_joint), so the agent's robot_state_publisher can complete the chain
                # pelvis->waist->torso->neck->{mid360_link, d435_link} and own those sensor
                # frames itself (no double-parent TF conflict). Robot stays upright -> 0 is right.
                ros2.publish_joint_states(
                    isaac_joint_names + ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"],
                    joint_pos + [0.0, 0.0, 0.0],
                    joint_vel + [0.0, 0.0, 0.0],
                    # Use the actual sim time (matches the lidar's IsaacReadSimulationTime); a
                    # step_count*dt stamp lags by the pre-loop warmup -> the lidar is "ahead" of
                    # the RSP TF -> "extrapolation into the future" and ICP aborts.
                    float(sim.current_time),
                )
                # Ground-truth odometry (no-op unless extras.ros2.ground_truth_odom). Exact
                # root pose + commanded body twist -> the agent skips icp_odometry, so nav
                # goals match physical motion (icp under-scales ground-dominated scans ~0.7x).
                ros2.publish_odometry(
                    robot.data.root_pos_w[0].cpu().tolist(),
                    root_quat,
                    (latest_cmd_vel[0], latest_cmd_vel[1]),
                    latest_cmd_vel[2],
                    float(sim.current_time),
                )

            # --- Publish state in CANONICAL order. Empty slots get zeros. ---
            for ci in range(min(len(canonical_to_isaac), len(low_state.motor_state))):
                ii = canonical_to_isaac[ci]
                if ii is None:
                    low_state.motor_state[ci].q = 0.0
                    low_state.motor_state[ci].dq = 0.0
                    low_state.motor_state[ci].tau_est = 0.0
                else:
                    low_state.motor_state[ci].q = joint_pos[ii]
                    low_state.motor_state[ci].dq = joint_vel[ii] if ii < len(joint_vel) else 0.0
                    low_state.motor_state[ci].tau_est = joint_torque[ii] if ii < len(joint_torque) else 0.0

            if len(root_quat) == 4:
                low_state.imu_state.quaternion[:] = root_quat

            low_state.tick += 1
            low_state.crc = crc.Crc(low_state)
            state_pub.Write(low_state)

            state_dict = lowstate_to_dict(low_state)
            # dex3 hand state — present so lerobot's dex3=True connect() doesn't time out.
            # g1.usd has no finger joints -> zero-filled; a g1-with-dex3 USD would pass indices.
            state_dict["left_hand_state"] = build_hand_state(joint_pos, joint_vel, joint_torque, None)
            state_dict["right_hand_state"] = build_hand_state(joint_pos, joint_vel, joint_torque, None)
            zmq_payload = json.dumps({"topic": kTopicLowState, "data": state_dict}).encode("utf-8")
            try:
                zmq_state_pub.send(zmq_payload, zmq.NOBLOCK)
            except zmq.Again:
                pass

            # Real-time pacing (extras.real_time_factor): keep the agent's sensor rates in
            # lock-step with wall-clock (default 1.0). Set >1 to run faster, <=0 to uncap.
            if ros2_cfg.enable and _rtf_target > 0:
                lag = (loop_t0 + (step_count + 1) * dt / _rtf_target) - time.monotonic()
                if lag > 0:
                    time.sleep(lag)

            step_count += 1
            if step_count <= 3 or step_count % 500 == 0:
                root_pos = robot.data.root_pos_w[0].cpu().tolist()
                print(f"[g1-sim] step {step_count} | tick={low_state.tick} | "
                      f"root_xyz=[{root_pos[0]:+.3f}, {root_pos[1]:+.3f}, {root_pos[2]:+.3f}]")

    except KeyboardInterrupt:
        print("\n[g1-sim] Shutting down")
    except Exception as e:
        print(f"\n[g1-sim] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if ros2 is not None:
            ros2.shutdown()
        zmq_state_pub.close()
        zmq_cmd_pull.close()
        zmq_ctx.term()
        sim.stop()
