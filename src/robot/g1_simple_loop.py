from __future__ import annotations
import os
import threading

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

class DDSHandler:
    """Handles all DDS communication with SONIC at a fixed 50Hz wall-clock rate."""

    def __init__(self, lowcmd_to_isaac, num_motors, publish_hz=50.0):
        self._lowcmd_to_isaac = lowcmd_to_isaac
        self._num_motors = num_motors
        self._publish_hz = publish_hz
        self._crc = CRC()
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

        self._latest_cmd = None
        self._low_state = unitree_hg_msg_dds__LowState_()
        self._torso_imu_state = IMUState_default()

        self._joint_pos = [0.0] * num_motors
        self._joint_vel = [0.0] * num_motors
        self._joint_torque = [0.0] * num_motors
        self._root_quat = [1.0, 0.0, 0.0, 0.0]
        self._root_ang_vel = [0.0, 0.0, 0.0]
        self._torso_quat = [1.0, 0.0, 0.0, 0.0]
        self._torso_ang_vel = [0.0, 0.0, 0.0]

    def start(self):
        ChannelFactoryInitialize(0)

        self._state_pub = ChannelPublisher("rt/lowstate", LowState_)
        self._state_pub.Init()

        self._torso_imu_pub = ChannelPublisher("rt/secondary_imu", IMUState_)
        self._torso_imu_pub.Init()

        self._cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        self._cmd_sub.Init(self._on_cmd, 32)

        self._running = True
        self._thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._thread.start()
        print("[DDSHandler] Started publishing at {:.0f}Hz".format(self._publish_hz))

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join()

    def _on_cmd(self, msg: LowCmd_):
        if self._crc.Crc(msg) != msg.crc:
            return
        with self._lock:
            self._latest_cmd = msg

    def get_latest_cmd(self):
        with self._lock:
            cmd = self._latest_cmd
            self._latest_cmd = None
            return cmd

    def update_state(self, robot, torso_body_idx):
        """Called from the sim loop to snapshot the latest robot state."""
        joint_pos = robot.data.joint_pos[0].cpu().tolist()
        joint_vel = robot.data.joint_vel[0].cpu().tolist()
        joint_torque = (
            robot.data.applied_torque[0].cpu().tolist()
            if hasattr(robot.data, "applied_torque") and robot.data.applied_torque is not None
            else [0.0] * robot.num_joints
        )
        root_quat = robot.data.root_quat_w[0].cpu().tolist()
        root_ang_vel = robot.data.root_ang_vel_w[0].cpu().tolist()
        torso_quat = robot.data.body_quat_w[0, torso_body_idx].cpu().tolist()
        torso_ang_vel = robot.data.body_ang_vel_w[0, torso_body_idx].cpu().tolist()

        with self._lock:
            self._joint_pos = joint_pos
            self._joint_vel = joint_vel
            self._joint_torque = joint_torque
            self._root_quat = root_quat
            self._root_ang_vel = root_ang_vel
            self._torso_quat = torso_quat
            self._torso_ang_vel = torso_ang_vel

    def _publish_loop(self):
        """Background thread: publishes rt/lowstate and rt/secondary_imu at fixed wall-clock rate."""
        period = 1.0 / self._publish_hz
        while self._running:
            step_start = time.monotonic()

            with self._lock:
                for i in range(self._num_motors):
                    isaac_idx = self._lowcmd_to_isaac[i]
                    self._low_state.motor_state[i].mode = 1
                    self._low_state.motor_state[i].q = self._joint_pos[isaac_idx]
                    self._low_state.motor_state[i].dq = self._joint_vel[isaac_idx]
                    self._low_state.motor_state[i].ddq = 0.0
                    self._low_state.motor_state[i].tau_est = self._joint_torque[isaac_idx]

                self._low_state.imu_state.quaternion[:] = self._root_quat
                self._low_state.imu_state.gyroscope[:] = self._root_ang_vel

                self._torso_imu_state.quaternion[:] = self._torso_quat
                self._torso_imu_state.gyroscope[:] = self._torso_ang_vel

            self._low_state.tick += 1
            self._low_state.crc = self._crc.Crc(self._low_state)
            self._state_pub.Write(self._low_state)
            self._torso_imu_pub.Write(self._torso_imu_state)

            elapsed = time.monotonic() - step_start
            sleep_time = period - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

def run_g1_sim(cfg, app) -> None:
    # Kit-dependent imports (require AppLauncher boot above)
    import isaaclab.sim as sim_utils
    from isaaclab.assets import Articulation
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    from robot.g1_cfg import G1_CYLINDER_MODEL_12_DEX_CFG as G1_CFG, LOWCMD_TO_ISAAC, NUM_MOTORS
    from isaacsim.core.utils.extensions import enable_extension
    from ros2.config import Ros2Config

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
    torso_body_idx = robot.body_names.index("torso_link")
    dds = DDSHandler(LOWCMD_TO_ISAAC, NUM_MOTORS)
    dds.start()

    # -- ROS2 Init --
    enable_extension("isaacsim.ros2.bridge")
    from ros2.bridge import Ros2SensorBridge
    ros2_cfg = Ros2Config.from_extras(getattr(cfg, "extras", None))
    ros2 = Ros2SensorBridge(ros2_cfg, cfg.robot.prim_path, sim.get_physics_dt())
    for _ in range(5):
        app.update()
    print("[g1-sim] ROS2 sensor bridge enabled")
    
    # -- Main loop --
    print(f"[g1-sim] Robot spawned with {robot.num_joints} joints, gravity on, implicit PD active")
    print(f"[g1-sim] Training-matched gains written to PhysX joint drives")
    dt = sim.get_physics_dt()
    last_pos_target = init_pos
    step_count = 0

    try:
        while app.is_running():
            step_start = time.monotonic()


            if band.enabled and select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                band.enabled = False
                zeros = torch.zeros(1, 3, device=cfg.device)
                robot.set_external_force_and_torque(zeros, zeros, body_ids=[0])
                print("[g1-sim] Elastic band released")

            cmd = dds.get_latest_cmd()
            if cmd is not None:
                pos_target = robot.data.joint_pos[0].clone()
                for i in range(NUM_MOTORS):
                    pos_target[LOWCMD_TO_ISAAC[i]] = float(cmd.motor_cmd[i].q)

                robot.set_joint_position_target(pos_target.unsqueeze(0))
                last_pos_target = pos_target.unsqueeze(0)
            else:
                robot.set_joint_position_target(last_pos_target)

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
            sim.step(render=(step_count % 3 == 0))
            ros2.tick()
            robot.update(dt)
            dds.update_state(robot, torso_body_idx)

            ros2.publish_joint_states(
                robot.joint_names,
                dds._joint_pos,
                dds._joint_vel,
                float(sim.current_time)
            )
            root_lin_vel = robot.data.root_lin_vel_w[0].cpu().tolist()
            root_ang_vel = robot.data.root_ang_vel_w[0].cpu().tolist()
            ros2.publish_odometry(
                robot.data.root_pos_w[0].cpu().tolist(),
                robot.data.root_quat_w[0].cpu().tolist(),
                (root_lin_vel[0], root_lin_vel[1]),
                root_ang_vel[2],
                float(sim.current_time),
            )

            elapsed = time.monotonic() - step_start
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

            step_count += 1
            wall_step = time.monotonic() - step_start
            if step_count % 200 == 0:
                print(f"[g1-sim] step={step_count} | loop_wall={wall_step*1000:.1f}ms | RTF={dt/wall_step:.3f}x")

    except KeyboardInterrupt:
        print("\n[g1-sim] Shutting down")
    except Exception as e:
        print(f"\n[g1-sim] CRASHED: {e}")
        import traceback
        traceback.print_exc()
    finally:
        dds.stop()
        sim.stop()
