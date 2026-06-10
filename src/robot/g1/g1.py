from __future__ import annotations

import os
from typing import TYPE_CHECKING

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
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import IMUState_, LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from robot.base import Robot
from sensors.sensor import SensorMount

if TYPE_CHECKING:
    from isaaclab.assets import Articulation
    from isaaclab.assets.articulation import ArticulationCfg


class ElasticBand:
    """Virtual spring-damper on the pelvis root body.

    Applies an external force+torque to hold the robot's base at a target
    position and upright orientation while gravity and joint PD drives settle
    the robot into a natural standing pose with feet on the ground.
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

        rot_err = root_quat[1:4] * 2.0
        torque = -self.kp_ang * rot_err - self.kd_ang * root_ang_vel

        return torch.cat([force, torque]).unsqueeze(0)


class G1Robot(Robot):
    """Unitree G1 29-DOF humanoid. DDS comms, publishes rt/lowstate every post_step."""

    urdf_path = os.path.join(os.path.dirname(__file__), "urdf", "main.urdf")

    def __init__(self, articulation: Articulation, sim):
        super().__init__(articulation, sim)

        from robot.g1.g1_cfg import LOWCMD_TO_ISAAC, NUM_MOTORS

        self._lowcmd_to_isaac = LOWCMD_TO_ISAAC
        self._num_motors = NUM_MOTORS
        self._band = ElasticBand(target_pos=list(articulation.cfg.init_state.pos))
        # Band release triggers (band stays on if neither is set):
        # - BAND_RELEASE_AFTER_CMD_S: N sim-seconds after the first lowcmd.
        #   Blind timer — only safe if the policy is known to be active by then.
        # - BAND_RELEASE_FILE: release when this file appears (checked every
        #   100 steps). Lets an orchestrator release exactly when the WBC
        #   policy is confirmed active, at any real-time factor.
        release_s = os.environ.get("BAND_RELEASE_AFTER_CMD_S")
        self._band_release_s = None if release_s is None else float(release_s)
        self._band_release_file = os.environ.get("BAND_RELEASE_FILE")
        self._steps_since_first_cmd = None
        self._step_parity = 0
        self._last_pos_target = articulation.data.default_joint_pos.clone()
        self._torso_body_idx = articulation.body_names.index("torso_link")
        # Vectorized lowcmd application: one indexed copy instead of 29
        # Python element-writes into a CUDA tensor (~0.7ms/step at 200Hz+).
        self._lowcmd_idx = torch.tensor(
            LOWCMD_TO_ISAAC[:NUM_MOTORS], dtype=torch.long, device=articulation.device
        )
        # SIM_SKIP_LOWCMD_CRC=1: trust the in-host DDS link; the CRC costs
        # ~0.15ms per message at up to 1kHz when SONIC's writer runs 2x.
        self._check_cmd_crc = os.environ.get("SIM_SKIP_LOWCMD_CRC") != "1"

        self._crc = CRC()
        self._low_state = unitree_hg_msg_dds__LowState_()
        self._torso_imu_state = IMUState_default()
        self._latest_cmd = None

    @staticmethod
    def get_articulation_cfg() -> ArticulationCfg:
        from robot.g1.g1_cfg import G1_CYLINDER_MODEL_12_DEX_CFG
        return G1_CYLINDER_MODEL_12_DEX_CFG

    def get_sensors(self) -> list[SensorMount]:
        return []

    def start_comms(self):
        ChannelFactoryInitialize(0)

        self._state_pub = ChannelPublisher("rt/lowstate", LowState_)
        self._state_pub.Init()

        self._torso_imu_pub = ChannelPublisher("rt/secondary_imu", IMUState_)
        self._torso_imu_pub.Init()

        self._cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        self._cmd_sub.Init(self._on_cmd, 32)

        print("[G1Robot] DDS started (rt/lowstate pub, rt/lowcmd sub)")

    def stop_comms(self):
        pass

    def _on_cmd(self, msg: LowCmd_):
        if self._check_cmd_crc and self._crc.Crc(msg) != msg.crc:
            return
        self._latest_cmd = msg

    def pre_step(self, dt: float):
        cmd = self._latest_cmd
        if cmd is not None:
            self._latest_cmd = None
            pos_target = self._articulation.data.joint_pos[0].clone()
            q = torch.tensor([cmd.motor_cmd[i].q for i in range(self._num_motors)],
                             dtype=pos_target.dtype)
            pos_target[self._lowcmd_idx] = q.to(pos_target.device, non_blocking=True)
            self._articulation.set_joint_position_target(pos_target.unsqueeze(0))
            self._last_pos_target = pos_target.unsqueeze(0)
            if self._steps_since_first_cmd is None:
                self._steps_since_first_cmd = 0
        else:
            self._articulation.set_joint_position_target(self._last_pos_target)

        if self._band.enabled:
            release = None
            if self._band_release_s is not None and self._steps_since_first_cmd is not None:
                self._steps_since_first_cmd += 1
                if self._steps_since_first_cmd * dt >= self._band_release_s:
                    release = f"{self._band_release_s}s sim after first lowcmd"
            if (
                release is None
                and self._band_release_file
                and self._step_parity % 100 == 0
                and os.path.exists(self._band_release_file)
            ):
                release = f"trigger file {self._band_release_file}"
            self._step_parity += 1
            if release is not None:
                self._band.enabled = False
                zero = self._articulation.data.root_pos_w.new_zeros((1, 3))
                self._articulation.set_external_force_and_torque(
                    zero, zero, body_ids=[0], is_global=True
                )
                print(f"[G1Robot] elastic band RELEASED ({release}) — robot is free",
                      flush=True)

        if self._band.enabled:
            root_pos = self._articulation.data.root_pos_w[0]
            root_quat = self._articulation.data.root_quat_w[0]
            root_lin_vel = self._articulation.data.root_lin_vel_w[0]
            root_ang_vel = self._articulation.data.root_ang_vel_w[0]
            # compute_wrench works in world-frame quantities; apply in world
            # frame too (default is_global=False applies in the LINK frame,
            # wrong once the base rotates away from identity).
            wrench = self._band.compute_wrench(root_pos, root_quat, root_lin_vel, root_ang_vel)
            self._articulation.set_external_force_and_torque(
                wrench[:, :3], wrench[:, 3:], body_ids=[0], is_global=True
            )

    def post_step(self, step_count: int, physics_dt: float, sim_time: float):
        art = self._articulation
        joint_pos = art.data.joint_pos[0].cpu().tolist()
        joint_vel = art.data.joint_vel[0].cpu().tolist()
        joint_torque = (
            art.data.applied_torque[0].cpu().tolist()
            if hasattr(art.data, "applied_torque") and art.data.applied_torque is not None
            else [0.0] * art.num_joints
        )
        root_quat = art.data.root_quat_w[0].cpu().tolist()
        root_ang_vel = art.data.root_ang_vel_w[0].cpu().tolist()
        torso_quat = art.data.body_quat_w[0, self._torso_body_idx].cpu().tolist()
        torso_ang_vel = art.data.body_ang_vel_w[0, self._torso_body_idx].cpu().tolist()

        for i in range(self._num_motors):
            isaac_idx = self._lowcmd_to_isaac[i]
            self._low_state.motor_state[i].mode = 1
            self._low_state.motor_state[i].q = joint_pos[isaac_idx]
            self._low_state.motor_state[i].dq = joint_vel[isaac_idx]
            self._low_state.motor_state[i].ddq = 0.0
            self._low_state.motor_state[i].tau_est = joint_torque[isaac_idx]

        self._low_state.imu_state.quaternion[:] = root_quat
        self._low_state.imu_state.gyroscope[:] = root_ang_vel

        self._torso_imu_state.quaternion[:] = torso_quat
        self._torso_imu_state.gyroscope[:] = torso_ang_vel

        self._low_state.tick += 1
        self._low_state.crc = self._crc.Crc(self._low_state)
        self._state_pub.Write(self._low_state)
        self._torso_imu_pub.Write(self._torso_imu_state)

        self.publish_joint_states(sim_time)
