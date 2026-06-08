from __future__ import annotations

import torch

from unitree_sdk2py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)
from unitree_sdk2py.idl.default import (
    unitree_hg_msg_dds__LowState_,
    unitree_hg_msg_dds__IMUState_ as IMUState_default,
)
from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import IMUState_, LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

class ElasticBand:
    """Virtual spring-damper on the pelvis root body.

    Applies an external force+torque to hold the robot's base at a target
    position and upright orientation while gravity and joint PD drives settle
    the robot into a natural standing pose with feet on the ground.

    Ported from GR00T-WBC's MuJoCo ElasticBand (unitree_sdk2py_bridge.py).
    """

    def __init__(self, target_pos, kp_pos=10000.0, kd_pos=1000.0, kp_ang=1000.0, kd_ang=10.0):
        self.target_pos = torch.tensor(target_pos, dtype=torch.float32)
        self.kp_pos = kp_pos
        self.kd_pos = kd_pos
        self.kp_ang = kp_ang
        self.kd_ang = kd_ang
        self.enabled = True

    def compute_wrench(self, root_pos, root_quat, root_lin_vel, root_ang_vel):
        """Compute [fx, fy, fz, tx, ty, tz] to apply on the root body."""
        target = self.target_pos.to(root_pos.device)
        delta_pos = target - root_pos
        force = self.kp_pos * delta_pos - self.kd_pos * root_lin_vel

        # Orientation error as rotation vector (small-angle: quat xyz ≈ rotvec/2)
        # root_quat is (w, x, y, z). For upright target, error is just the xyz components.
        rot_err = root_quat[1:4] * 2.0  # approximate rotvec for small angles from identity
        torque = -self.kp_ang * rot_err - self.kd_ang * root_ang_vel

        return torch.cat([force, torque]).unsqueeze(0)

def publish_state(robot, low_state, state_pub, torso_imu_state, torso_imu_pub, torso_body_idx, crc, lowcmd_to_isaac, num_motors):
    """Fill and publish LowState_ and torso IMU from the current articulation state."""
    joint_pos = robot.data.joint_pos[0].cpu().tolist()
    joint_vel = robot.data.joint_vel[0].cpu().tolist()
    joint_torque = (
        robot.data.applied_torque[0].cpu().tolist()
        if hasattr(robot.data, "applied_torque") and robot.data.applied_torque is not None
        else [0.0] * robot.num_joints
    )

    for i in range(num_motors):
        isaac_idx = lowcmd_to_isaac[i]
        low_state.motor_state[i].mode = 1
        low_state.motor_state[i].q = joint_pos[isaac_idx]
        low_state.motor_state[i].dq = joint_vel[isaac_idx]
        low_state.motor_state[i].ddq = 0.0
        low_state.motor_state[i].tau_est = joint_torque[isaac_idx]

    root_quat = robot.data.root_quat_w[0].cpu().tolist()
    low_state.imu_state.quaternion[:] = root_quat

    root_ang_vel = robot.data.root_ang_vel_w[0].cpu().tolist()
    low_state.imu_state.gyroscope[:] = root_ang_vel

    low_state.tick += 1
    low_state.crc = crc.Crc(low_state)
    state_pub.Write(low_state)

    torso_quat = robot.data.body_quat_w[0, torso_body_idx].cpu().tolist()
    torso_ang_vel = robot.data.body_ang_vel_w[0, torso_body_idx].cpu().tolist()
    torso_imu_state.quaternion[:] = torso_quat
    torso_imu_state.gyroscope[:] = torso_ang_vel
    torso_imu_pub.Write(torso_imu_state)


def run_g1_sim(cfg, app) -> None:
    # Kit-dependent imports (require AppLauncher boot above)
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    from robot.g1_cfg import G1_CYLINDER_MODEL_12_DEX_CFG as G1_CFG, LOWCMD_TO_ISAAC, NUM_MOTORS

    def resolve_path(path: str) -> str:
        if path.startswith("${NUCLEUS}"):
            return path.replace("${NUCLEUS}", ISAAC_NUCLEUS_DIR, 1)
        return path

    # -- SimulationContext --
    sim_cfg = SimulationCfg(dt=cfg.physics_dt, device=cfg.device)
    sim = SimulationContext(sim_cfg)

    if cfg.asset_path:
        scene_path = resolve_path(cfg.asset_path)
        print(f"[g1-sim] Spawning scene: {scene_path}")
        scene_cfg = sim_utils.UsdFileCfg(usd_path=scene_path)
        scene_cfg.func("/World/Scene", scene_cfg)

    robot_config = G1_CFG
    robot_config.init_state.pos = cfg.robot.translation
    robot_config = robot_config.replace(prim_path=cfg.robot.prim_path)

    print("Created robot config")

    robot = Articulation(cfg=robot_config)

    sim.reset()
    robot.reset()

    # Snap the robot back to init pose and set position targets to match.
    # sim.reset() internally steps physics once with targets=0, so the robot may
    # have drifted. This mirrors what ManagerBasedRLEnv.reset() does: write default
    # joint positions as both state and target, then commit to PhysX.
    init_pos = robot.data.default_joint_pos.clone()
    init_vel = init_pos.new_zeros(init_pos.shape)
    robot.write_joint_state_to_sim(init_pos, init_vel)
    robot.set_joint_position_target(init_pos)
    robot.write_data_to_sim()
    sim.step(render=False)
    robot.update(sim.get_physics_dt())    

    print("Initial position")
    print(init_pos)

    print(f"Joint ordering: {robot.joint_names}")

    # Elastic band holds the pelvis at spawn position while the robot settles
    band = ElasticBand(target_pos=list(cfg.robot.translation))

    # -- DDS --
    ChannelFactoryInitialize(0)
    crc = CRC()

    state_pub = ChannelPublisher("rt/lowstate", LowState_)
    state_pub.Init()

    torso_imu_state = IMUState_default()
    torso_imu_pub = ChannelPublisher("rt/secondary_imu", IMUState_)
    torso_imu_pub.Init()

    torso_body_idx = robot.body_names.index("torso_link")

    latest_cmd: list[LowCmd_ | None] = [None]

    def on_cmd(msg: LowCmd_):
        if crc.Crc(msg) != msg.crc:
            return
        latest_cmd[0] = msg

    cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
    cmd_sub.Init(on_cmd, 32)

    low_state = unitree_hg_msg_dds__LowState_()
    print("[g1-sim] DDS channels ready (rt/lowstate pub, rt/lowcmd sub)")
    
    # -- Main loop --
    print(f"[g1-sim] Robot spawned with {robot.num_joints} joints, gravity on, implicit PD active")
    print(f"[g1-sim] Training-matched gains written to PhysX joint drives")
    dt = sim.get_physics_dt()
    first_command_received = False

    cmd_list = []

    try:
        while app.is_running():

            # Apply motion command
            cmd = latest_cmd[0]
            if cmd is not None:
                latest_cmd[0] = None

                # if not first_command_received:
                #     first_command_received = True
                #     band.enabled = False
                #     print("Disabled elastic band")

                pos_target = robot.data.joint_pos[0].clone()
                for i in range(NUM_MOTORS):
                    pos_target[LOWCMD_TO_ISAAC[i]] = float(cmd.motor_cmd[i].q)

                # print("Actual joint state at present time")
                # print(robot.data.joint_pos[0].clone())

                # print("Sonic target, unmapped")
                # print([float(cmd.motor_cmd[i].q) for i in range(pos_target.shape[0])])

                robot.set_joint_position_target(pos_target.unsqueeze(0))

                cmd_list.append(
                    {
                        "origin": "sonic",
                        "joint_target": pos_target.cpu().tolist(),
                        "current_pos": robot.data.joint_pos[0].cpu().tolist()
                    }
                )
            else:
                # If we don't have a low command, we fallback to the debug pose
                # robot.write_joint_state_to_sim(init_pos, init_vel)
                robot.set_joint_position_target(init_pos)

                cmd_list.append(
                    {
                        "origin": "default",
                        "joint_target": init_pos[0].cpu().tolist(),
                        "current_pos": robot.data.joint_pos[0].cpu().tolist()
                    }
                )

            # Apply elastic band wrench to the root body
            if band.enabled:
                root_pos = robot.data.root_pos_w[0]
                root_quat = robot.data.root_quat_w[0]
                root_lin_vel = robot.data.root_lin_vel_w[0]
                root_ang_vel = robot.data.root_ang_vel_w[0]
                wrench = band.compute_wrench(root_pos, root_quat, root_lin_vel, root_ang_vel)
                robot.set_external_force_and_torque(
                    wrench[:, :3],
                    wrench[:, 3:],
                    body_ids=[0],
                )

            robot.write_data_to_sim()
            sim.step()

            robot.update(dt)
            publish_state(robot, low_state, state_pub, torso_imu_state, torso_imu_pub, torso_body_idx, crc, LOWCMD_TO_ISAAC, NUM_MOTORS)

            import json
            with open("position_log.jsonl", "a") as file:
                for entry in cmd_list:
                    file.write(json.dumps(entry) + "\n")
            cmd_list.clear()
            print("wrote file")
    except KeyboardInterrupt:
        print("\n[g1-sim] Shutting down")
    except Exception as e:
        print(f"\n[g1-sim] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        sim.stop()
