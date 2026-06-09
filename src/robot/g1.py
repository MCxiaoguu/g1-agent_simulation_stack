"""G1/G1-D robot controller in Isaac Sim — SimulationContext + Articulation.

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
import os
import time

import torch

from unitree_sdk2py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from bridge.g1_constants import (
    NUM_MOTORS,
    kAgvMaxAngularVel,
    kAgvMaxColumnVel,
    kAgvMaxLinearVel,
    kApiIdAgvHeightAdjust,
    kApiIdAgvMove,
    kTopicAgvRequest,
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
    from isaaclab_assets.robots.unitree import G1_CFG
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

    # Training-matched PD gains (armature-derived, from gear_sonic policy_parameters.hpp).
    # These are written into the PhysX joint drives so the implicit integrator holds the
    # robot and responds to position targets identically to eval_agent_trl.py.
    ARMATURE_5020 = 0.003609725
    ARMATURE_7520_14 = 0.010177520
    ARMATURE_7520_22 = 0.025101925
    ARMATURE_4010 = 0.00425
    NATURAL_FREQ = 10.0 * 2.0 * 3.1415926535
    DAMPING_RATIO = 2.0

    STIFFNESS_5020 = ARMATURE_5020 * NATURAL_FREQ ** 2
    STIFFNESS_7520_14 = ARMATURE_7520_14 * NATURAL_FREQ ** 2
    STIFFNESS_7520_22 = ARMATURE_7520_22 * NATURAL_FREQ ** 2
    STIFFNESS_4010 = ARMATURE_4010 * NATURAL_FREQ ** 2

    DAMPING_5020 = 2.0 * DAMPING_RATIO * ARMATURE_5020 * NATURAL_FREQ
    DAMPING_7520_14 = 2.0 * DAMPING_RATIO * ARMATURE_7520_14 * NATURAL_FREQ
    DAMPING_7520_22 = 2.0 * DAMPING_RATIO * ARMATURE_7520_22 * NATURAL_FREQ
    DAMPING_4010 = 2.0 * DAMPING_RATIO * ARMATURE_4010 * NATURAL_FREQ

    ros2_cfg = Ros2Config.from_extras(getattr(cfg, "extras", None))
    ros2 = None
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
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets.articulation import ArticulationCfg

    # Training-matched G1 config: 29-DOF URDF with implicit actuators using the
    # armature-derived gains from gear_sonic. Matches G1_CYLINDER_MODEL_12_DEX_CFG.
    G1_NVIDIA_CFG = ArticulationCfg(
        spawn=sim_utils.UrdfFileCfg(
            fix_base=False,
            replace_cylinders_with_capsules=True,
            asset_path="assets/robots/g1_nvidia/main.urdf",
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=4,
            ),
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0, damping=0)
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.76),
            joint_pos={
                ".*_hip_pitch_joint": -0.312,
                ".*_knee_joint": 0.669,
                ".*_ankle_pitch_joint": -0.363,
                ".*_elbow_joint": 0.6,
                "left_shoulder_roll_joint": 0.2,
                "left_shoulder_pitch_joint": 0.2,
                "right_shoulder_roll_joint": -0.2,
                "right_shoulder_pitch_joint": 0.2,
            },
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=0.9,
        actuators={
            "legs": ImplicitActuatorCfg(
                joint_names_expr=[
                    ".*_hip_yaw_joint",
                    ".*_hip_roll_joint",
                    ".*_hip_pitch_joint",
                    ".*_knee_joint",
                ],
                effort_limit_sim={
                    ".*_hip_yaw_joint": 88.0,
                    ".*_hip_roll_joint": 139.0,
                    ".*_hip_pitch_joint": 139.0,
                    ".*_knee_joint": 139.0,
                },
                velocity_limit_sim={
                    ".*_hip_yaw_joint": 32.0,
                    ".*_hip_roll_joint": 20.0,
                    ".*_hip_pitch_joint": 20.0,
                    ".*_knee_joint": 20.0,
                },
                stiffness={
                    ".*_hip_pitch_joint": STIFFNESS_7520_22,
                    ".*_hip_roll_joint": STIFFNESS_7520_22,
                    ".*_hip_yaw_joint": STIFFNESS_7520_14,
                    ".*_knee_joint": STIFFNESS_7520_22,
                },
                damping={
                    ".*_hip_pitch_joint": DAMPING_7520_22,
                    ".*_hip_roll_joint": DAMPING_7520_22,
                    ".*_hip_yaw_joint": DAMPING_7520_14,
                    ".*_knee_joint": DAMPING_7520_22,
                },
                armature={
                    ".*_hip_pitch_joint": ARMATURE_7520_22,
                    ".*_hip_roll_joint": ARMATURE_7520_22,
                    ".*_hip_yaw_joint": ARMATURE_7520_14,
                    ".*_knee_joint": ARMATURE_7520_22,
                },
            ),
            "feet": ImplicitActuatorCfg(
                effort_limit_sim=50.0,
                velocity_limit_sim=37.0,
                joint_names_expr=[".*_ankle_pitch_joint", ".*_ankle_roll_joint"],
                stiffness=2.0 * STIFFNESS_5020,
                damping=2.0 * DAMPING_5020,
                armature=2.0 * ARMATURE_5020,
            ),
            "waist": ImplicitActuatorCfg(
                effort_limit_sim=50,
                velocity_limit_sim=37.0,
                joint_names_expr=["waist_roll_joint", "waist_pitch_joint"],
                stiffness=2.0 * STIFFNESS_5020,
                damping=2.0 * DAMPING_5020,
                armature=2.0 * ARMATURE_5020,
            ),
            "waist_yaw": ImplicitActuatorCfg(
                effort_limit_sim=88,
                velocity_limit_sim=32.0,
                joint_names_expr=["waist_yaw_joint"],
                stiffness=STIFFNESS_7520_14,
                damping=DAMPING_7520_14,
                armature=ARMATURE_7520_14,
            ),
            "arms": ImplicitActuatorCfg(
                joint_names_expr=[
                    ".*_shoulder_pitch_joint",
                    ".*_shoulder_roll_joint",
                    ".*_shoulder_yaw_joint",
                    ".*_elbow_joint",
                    ".*_wrist_roll_joint",
                    ".*_wrist_pitch_joint",
                    ".*_wrist_yaw_joint",
                ],
                effort_limit_sim={
                    ".*_shoulder_pitch_joint": 25.0,
                    ".*_shoulder_roll_joint": 25.0,
                    ".*_shoulder_yaw_joint": 25.0,
                    ".*_elbow_joint": 25.0,
                    ".*_wrist_roll_joint": 25.0,
                    ".*_wrist_pitch_joint": 5.0,
                    ".*_wrist_yaw_joint": 5.0,
                },
                velocity_limit_sim={
                    ".*_shoulder_pitch_joint": 37.0,
                    ".*_shoulder_roll_joint": 37.0,
                    ".*_shoulder_yaw_joint": 37.0,
                    ".*_elbow_joint": 37.0,
                    ".*_wrist_roll_joint": 37.0,
                    ".*_wrist_pitch_joint": 22.0,
                    ".*_wrist_yaw_joint": 22.0,
                },
                stiffness={
                    ".*_shoulder_pitch_joint": STIFFNESS_5020,
                    ".*_shoulder_roll_joint": STIFFNESS_5020,
                    ".*_shoulder_yaw_joint": STIFFNESS_5020,
                    ".*_elbow_joint": STIFFNESS_5020,
                    ".*_wrist_roll_joint": STIFFNESS_5020,
                    ".*_wrist_pitch_joint": STIFFNESS_4010,
                    ".*_wrist_yaw_joint": STIFFNESS_4010,
                },
                damping={
                    ".*_shoulder_pitch_joint": DAMPING_5020,
                    ".*_shoulder_roll_joint": DAMPING_5020,
                    ".*_shoulder_yaw_joint": DAMPING_5020,
                    ".*_elbow_joint": DAMPING_5020,
                    ".*_wrist_roll_joint": DAMPING_5020,
                    ".*_wrist_pitch_joint": DAMPING_4010,
                    ".*_wrist_yaw_joint": DAMPING_4010,
                },
                armature={
                    ".*_shoulder_pitch_joint": ARMATURE_5020,
                    ".*_shoulder_roll_joint": ARMATURE_5020,
                    ".*_shoulder_yaw_joint": ARMATURE_5020,
                    ".*_elbow_joint": ARMATURE_5020,
                    ".*_wrist_roll_joint": ARMATURE_5020,
                    ".*_wrist_pitch_joint": ARMATURE_4010,
                    ".*_wrist_yaw_joint": ARMATURE_4010,
                },
            ),
        },
    )

    ROBOT_CFGS = {
        "g1": (G1_CFG, None, False),
        "g1_nvidia": (G1_NVIDIA_CFG, None, False),
        "g1d": (G1D_CFG, G1D_CANONICAL_JOINTS, True),
    }

    def load_robot_cfg(cfg_path: str):
        if cfg_path in ROBOT_CFGS:
            return ROBOT_CFGS[cfg_path]
        raise ValueError(f"Unknown robot cfg: {cfg_path}. Available: {list(ROBOT_CFGS)}")

    robot_usd = resolve_path(cfg.robot.usd_path) if cfg.robot and getattr(cfg.robot, "usd_path", None) else None
    robot_urdf = getattr(cfg.robot, "urdf_path", None) if cfg.robot else None
    robot_cfg_name = cfg.robot.cfg_path if cfg.robot and cfg.robot.cfg_path else "g1"
    base_cfg, canonical_joints, has_agv = load_robot_cfg(robot_cfg_name)
    robot_cfg = base_cfg.replace(prim_path=cfg.robot.prim_path if cfg.robot else "/World/Robot")

    if robot_usd:
        robot_cfg.spawn.usd_path = robot_usd
    elif robot_urdf:
        robot_cfg.spawn.asset_path = robot_urdf
    if cfg.robot and cfg.robot.translation:
        robot_cfg.init_state.pos = cfg.robot.translation
    if cfg.robot and getattr(cfg.robot, "rotation", None):
        robot_cfg.init_state.rot = cfg.robot.rotation  # (w,x,y,z); serve must apply it too

    print(f"[g1-sim] Using robot config: {robot_cfg_name}")

    robot = Articulation(cfg=robot_cfg)

    sim.reset()
    robot.reset()

    # Write training-matched PD gains into the PhysX joint drives (implicit actuator model).
    # First zero out whatever the USD/URDF had, then set the exact values from training.
    # This matches eval_agent_trl.py: URDF gains zeroed via JointDriveCfg(stiffness=0, damping=0),
    # then ImplicitActuator writes the armature-derived stiffness/damping into the sim.
    isaac_joint_names_init = robot.joint_names
    stiffness_tensor = torch.zeros(1, robot.num_joints, device=robot.device)
    damping_tensor = torch.zeros(1, robot.num_joints, device=robot.device)

    # Per-joint gain assignment keyed by joint name substring
    GAIN_MAP = {
        "hip_pitch": (STIFFNESS_7520_22, DAMPING_7520_22),
        "hip_roll": (STIFFNESS_7520_22, DAMPING_7520_22),
        "hip_yaw": (STIFFNESS_7520_14, DAMPING_7520_14),
        "knee": (STIFFNESS_7520_22, DAMPING_7520_22),
        "ankle_pitch": (2.0 * STIFFNESS_5020, 2.0 * DAMPING_5020),
        "ankle_roll": (2.0 * STIFFNESS_5020, 2.0 * DAMPING_5020),
        "waist_yaw": (STIFFNESS_7520_14, DAMPING_7520_14),
        "waist_roll": (2.0 * STIFFNESS_5020, 2.0 * DAMPING_5020),
        "waist_pitch": (2.0 * STIFFNESS_5020, 2.0 * DAMPING_5020),
        "shoulder_pitch": (STIFFNESS_5020, DAMPING_5020),
        "shoulder_roll": (STIFFNESS_5020, DAMPING_5020),
        "shoulder_yaw": (STIFFNESS_5020, DAMPING_5020),
        "elbow": (STIFFNESS_5020, DAMPING_5020),
        "wrist_roll": (STIFFNESS_5020, DAMPING_5020),
        "wrist_pitch": (STIFFNESS_4010, DAMPING_4010),
        "wrist_yaw": (STIFFNESS_4010, DAMPING_4010),
    }

    for idx, jname in enumerate(isaac_joint_names_init):
        for key, (kp, kd) in GAIN_MAP.items():
            if key in jname:
                stiffness_tensor[0, idx] = kp
                damping_tensor[0, idx] = kd
                break

    robot.write_joint_stiffness_to_sim(stiffness_tensor)
    robot.write_joint_damping_to_sim(damping_tensor)

    armature_tensor = torch.zeros(1, robot.num_joints, device=robot.device)
    ARMATURE_MAP = {
        "hip_pitch": ARMATURE_7520_22,
        "hip_roll": ARMATURE_7520_22,
        "hip_yaw": ARMATURE_7520_14,
        "knee": ARMATURE_7520_22,
        "ankle_pitch": 2.0 * ARMATURE_5020,
        "ankle_roll": 2.0 * ARMATURE_5020,
        "waist_yaw": ARMATURE_7520_14,
        "waist_roll": 2.0 * ARMATURE_5020,
        "waist_pitch": 2.0 * ARMATURE_5020,
        "shoulder_pitch": ARMATURE_5020,
        "shoulder_roll": ARMATURE_5020,
        "shoulder_yaw": ARMATURE_5020,
        "elbow": ARMATURE_5020,
        "wrist_roll": ARMATURE_5020,
        "wrist_pitch": ARMATURE_4010,
        "wrist_yaw": ARMATURE_4010,
    }
    for idx, jname in enumerate(isaac_joint_names_init):
        for key, armature in ARMATURE_MAP.items():
            if key in jname:
                armature_tensor[0, idx] = armature
                break
    robot.write_joint_armature_to_sim(armature_tensor)

    # Set initial position targets so the implicit PD holds the robot at spawn pose
    robot.set_joint_position_target(robot.data.joint_pos.clone())

    print(f"[g1-sim] Robot spawned with {robot.num_joints} joints, gravity on, implicit PD active")
    print(f"[g1-sim] Training-matched gains written to PhysX joint drives")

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
    ChannelFactoryInitialize(0)
    crc = CRC()

    state_pub = ChannelPublisher("rt/lowstate", LowState_)
    state_pub.Init()

    latest_cmd: list[LowCmd_ | None] = [None]
    latest_agv: list[float] = [0.0, 0.0, 0.0, 0.0]  # vx, vy, vyaw, vz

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

    # -- Main loop --
    print("[g1-sim] Entering main loop (Ctrl+C to exit)")
    dt = sim.get_physics_dt()
    # The sensor publish rate follows sim.render() (the OmniGraph gate does NOT throttle it),
    # so throttle render+publish to ~10 Hz when ROS is on — dense lidar at a low rate lets the
    # agent's rtabmap keep up under QEMU while staying dense enough for ICP.
    _ros2_pub_hz = float((getattr(cfg, "extras", None) or {}).get("ros2_publish_hz", 3.0))
    ros2_render_every = max(1, round((1.0 / cfg.physics_dt) / _ros2_pub_hz))
    # State read (.cpu() GPU syncs) + joint_states/odom/TF/DDS/ZMQ ran every physics step
    # (200 Hz), each stalling the GPU pipeline. Decimate that publishing to state_publish_hz
    # (default 40 Hz, ample for the agent's SLAM + control) so the loop can reach the 1x
    # real-time cap. Physics + command application stay at 200 Hz.
    _state_pub_hz = float((getattr(cfg, "extras", None) or {}).get("state_publish_hz", 40.0))
    state_pub_every = max(1, round((1.0 / cfg.physics_dt) / _state_pub_hz))
    # Real-time pacing target. 1.0 = lock to wall-clock (default; keeps the closed-loop agent and
    # the QEMU rtabmap in sync). >1 runs faster than real-time (spends the spare GPU/CPU, but the
    # sensors then outrun the agent — use only for non-agent / data-gen runs). <=0 = uncapped.
    _rtf_target = float((getattr(cfg, "extras", None) or {}).get("real_time_factor", 1.0))
    step_count = 0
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
            # --- Build joint targets ---
            # Start from current state so untouched joints hold their pose.
            pos_isaac = robot.data.joint_pos[0].clone()
            vel_isaac = torch.zeros_like(pos_isaac)
            sent_targets = False

            cmd = latest_cmd[0]
            if cmd is not None:
                latest_cmd[0] = None
                # # First DDS command received — placeholder for future use.
                # if not first_cmd_received:
                #     first_cmd_received = True
                #     print("[g1-sim] First DDS command received")

                # Apply position targets from the DDS LowCmd message. The PhysX implicit
                # PD drives (with training-matched stiffness/damping) compute the torques
                # internally, matching eval_agent_trl.py's JointPositionAction approach.
                pos_target = robot.data.joint_pos[0].clone()
                n = min(NUM_MOTORS, len(canonical_to_isaac))
                for ci in range(n):
                    ii = canonical_to_isaac[ci]
                    if ii is None:
                        continue
                    mc = cmd.motor_cmd[ci]
                    pos_target[ii] = float(mc.q)
                robot.set_joint_position_target(pos_target.unsqueeze(0))
                sent_targets = True
                apply_count += 1
                if apply_count <= 3 or apply_count % 200 == 0:
                    print(f"[g1-sim] APPLY lowcmd #{apply_count} (position target mode)")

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

            if sent_targets and has_agv:
                robot.set_joint_position_target(pos_isaac.unsqueeze(0))
                robot.set_joint_velocity_target(vel_isaac.unsqueeze(0))

            # --- Step sim ---
            robot.write_data_to_sim()
            # render=False: step PHYSICS only. Rendering is done explicitly below at the
            # sensor rate, not every physics step — this is what lets the sim reach real-time.
            sim.step(render=False)
            if ros2 is None or step_count % ros2_render_every == 0:
                sim.render()
                if ros2 is not None:
                    ros2.tick()
                    if rec_cam_dir:
                        ros2.record_frame(rec_cam_dir)
            robot.update(dt)

            # Decimate the heavy per-step work — state read (.cpu() GPU syncs) + joint_states/
            # odom/TF/DDS/ZMQ — to state_pub_every. This is what frees the loop to reach the 1x
            # cap; physics + command application still run at 200 Hz.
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
                # root pose + physics-derived velocity for nav controller feedback.
                root_lin_vel = robot.data.root_lin_vel_w[0].cpu().tolist()
                root_ang_vel = robot.data.root_ang_vel_w[0].cpu().tolist()
                ros2.publish_odometry(
                    robot.data.root_pos_w[0].cpu().tolist(),
                    root_quat,
                    (root_lin_vel[0], root_lin_vel[1]),
                    root_ang_vel[2],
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
        sim.stop()
