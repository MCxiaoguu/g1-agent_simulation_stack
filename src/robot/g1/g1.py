from __future__ import annotations

import os
from typing import TYPE_CHECKING

import torch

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
    """Unitree G1 29-DOF humanoid."""

    urdf_path = os.path.join(os.path.dirname(__file__), "urdf", "main.urdf")

    def __init__(self, articulation: Articulation, sim):
        super().__init__(articulation, sim)
        self._band = ElasticBand(target_pos=list(articulation.cfg.init_state.pos))

    @staticmethod
    def get_articulation_cfg() -> ArticulationCfg:
        from robot.g1.g1_cfg import G1_CYLINDER_MODEL_12_DEX_CFG
        return G1_CYLINDER_MODEL_12_DEX_CFG

    def get_sensors(self) -> list[SensorMount]:
        return []

    def start_comms(self):
        pass

    def stop_comms(self):
        pass

    def pre_step(self, dt: float):
        if self._band.enabled:
            root_pos = self._articulation.data.root_pos_w[0]
            root_quat = self._articulation.data.root_quat_w[0]
            root_lin_vel = self._articulation.data.root_lin_vel_w[0]
            root_ang_vel = self._articulation.data.root_ang_vel_w[0]
            wrench = self._band.compute_wrench(root_pos, root_quat, root_lin_vel, root_ang_vel)
            self._articulation.set_external_force_and_torque(
                wrench[:, :3], wrench[:, 3:], body_ids=[0]
            )

    def post_step(self, step_count: int, physics_dt: float, sim_time: float):
        pass
