from __future__ import annotations
import os

import json
import select
import sys
import time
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
    
# class EverythingLogger:

#     buffer: dict[str, any] = {}

#     def __init__(self):
#         # clean up old log
#         log_path = "position_log.jsonl"
#         if os.path.exists(log_path):
#             os.remove(log_path)
#         self.log_file = open(log_path, "a")

#     def _dds_to_json(self, dds_message) -> dict:
#         if hasattr(dds_message, 'motor_cmd'):
#             # LowCmd_
#             motors = []
#             for i in range(29):
#                 m = dds_message.motor_cmd[i]
#                 motors.append({
#                     "q": float(m.q),
#                     "dq": float(m.dq),
#                     "kp": float(m.kp),
#                     "kd": float(m.kd),
#                     "tau": float(m.tau),
#                 })
#             return {
#                 "motor_cmd": motors,
#                 "mode_pr": int(dds_message.mode_pr),
#                 "mode_machine": int(dds_message.mode_machine),
#                 "crc": int(dds_message.crc),
#             }
#         elif hasattr(dds_message, 'motor_state'):
#             # LowState_
#             motors = []
#             for i in range(29):
#                 m = dds_message.motor_state[i]
#                 motors.append({
#                     "mode": int(m.mode),
#                     "q": float(m.q),
#                     "dq": float(m.dq),
#                     "ddq": float(m.ddq),
#                     "tau_est": float(m.tau_est),
#                 })
#             return {
#                 "motor_state": motors,
#                 "imu_quaternion": list(dds_message.imu_state.quaternion),
#                 "imu_gyroscope": list(dds_message.imu_state.gyroscope),
#                 "tick": int(dds_message.tick),
#             }
#         elif hasattr(dds_message, 'quaternion'):
#             # IMUState_
#             return {
#                 "quaternion": list(dds_message.quaternion),
#                 "gyroscope": list(dds_message.gyroscope),
#             }
#         else:
#             return str(dds_message)

#     def add(self, key, item):

#         if "dds" in key:
#             item = self._dds_to_json(item)

#         self.buffer[key] = item

#     def commit(self):
#         self.log_file.write(json.dumps(self.buffer) + "\n")
#         self.log_file.flush()
#         self.buffer = {}

def publish_state(robot, low_state, state_pub, torso_imu_state, torso_imu_pub, torso_body_idx, crc, lowcmd_to_isaac, num_motors):
    """Fill and publish LowState_ and torso IMU from the current articulation state."""
    joint_pos = robot.data.joint_pos[0].cpu().tolist()
    joint_vel = robot.data.joint_vel[0].cpu().tolist()
    joint_torque = (
        robot.data.applied_torque[0].cpu().tolist()
        if hasattr(robot.data, "applied_torque") and robot.data.applied_torque is not None
        else [0.0] * robot.num_joints
    )

    # log_writer.add("joint_pos", joint_pos)
    # log_writer.add("joint_vel", joint_vel)
    # log_writer.add("joint_torq", joint_torque)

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

    # log_writer.add("dds_low_state_post_step", low_state)
    # log_writer.add("dds_torso_imu_post_step", torso_imu_state)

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
    print(cfg.physics_dt)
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

    # log_writer = EverythingLogger()
    last_pos_target = init_pos
    rtf_wall_start = time.monotonic()
    rtf_step_count = 0

    try:
        while app.is_running():
            step_start = time.monotonic()

            rtf_step_count += 1
            if rtf_step_count % 200 == 0:
                elapsed_wall = time.monotonic() - rtf_wall_start
                elapsed_sim = rtf_step_count * dt
                print(f"[g1-sim] RTF={elapsed_sim/elapsed_wall:.3f}x | step={rtf_step_count} | sim_t={elapsed_sim:.2f}s | wall_t={elapsed_wall:.2f}s")


            if band.enabled and select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                band.enabled = False
                zeros = torch.zeros(1, 3, device=cfg.device)
                robot.set_external_force_and_torque(zeros, zeros, body_ids=[0])
                print("[g1-sim] Elastic band released")

            cmd = latest_cmd[0]
            if cmd is not None:
                latest_cmd[0] = None

                pos_target = robot.data.joint_pos[0].clone()
                for i in range(NUM_MOTORS):
                    pos_target[LOWCMD_TO_ISAAC[i]] = float(cmd.motor_cmd[i].q)

                robot.set_joint_position_target(pos_target.unsqueeze(0))
                last_pos_target = pos_target.unsqueeze(0)

                # log_writer.add("cmd_source", "sonic")
                # log_writer.add("pos_cmd", pos_target.cpu().tolist())
                # log_writer.add("dds_low_cmd", cmd)
            else:
                robot.set_joint_position_target(last_pos_target)

                # log_writer.add("cmd_source", "init")
                # log_writer.add("pos_cmd", init_pos[0].cpu().tolist())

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

                # log_writer.add("band_enabled", True)

            robot.write_data_to_sim()
            sim.step()

            robot.update(dt)
            publish_state(robot, low_state, state_pub, torso_imu_state, torso_imu_pub, torso_body_idx, crc, LOWCMD_TO_ISAAC, NUM_MOTORS)

            # log_writer.add("actuator_stiffness", robot.actuators["legs"].stiffness[0].cpu().tolist()
            #                + robot.actuators["feet"].stiffness[0].cpu().tolist()
            #                + robot.actuators["waist"].stiffness[0].cpu().tolist()
            #                + robot.actuators["waist_yaw"].stiffness[0].cpu().tolist()
            #                + robot.actuators["arms"].stiffness[0].cpu().tolist())
            # log_writer.add("actuator_damping", robot.actuators["legs"].damping[0].cpu().tolist()
            #                + robot.actuators["feet"].damping[0].cpu().tolist()
            #                + robot.actuators["waist"].damping[0].cpu().tolist()
            #                + robot.actuators["waist_yaw"].damping[0].cpu().tolist()
            #                + robot.actuators["arms"].damping[0].cpu().tolist())

            # log_writer.add("sim_time", float(sim.current_time))
            # log_writer.add("wall_time", time.monotonic())
            # log_writer.commit()

            elapsed = time.monotonic() - step_start
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\n[g1-sim] Shutting down")
    except Exception as e:
        print(f"\n[g1-sim] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        sim.stop()
