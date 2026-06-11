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
from robot.g1.arm_override import ArmOverride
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

        import isaaclab.sim as sim_utils
        from isaaclab.sim.utils import bind_physics_material

        from robot.g1.g1_cfg import LOWCMD_TO_ISAAC, NUM_MOTORS

        # Bind a high-friction material to all robot collision prims. Without
        # it the feet get PhysX defaults (~0.5 friction) while SONIC's training
        # assumes ~1.0: straight gait tolerates the deficit but yaw pivots slip
        # and the robot falls mid-turn. combine_mode max beats the scene floor.
        # (This IsaacLab version's UrdfFileCfg has no physics_material field,
        # so bind post-spawn — same calls newer spawn_from_urdf makes.)
        mat_path = "/World/PhysicsMaterials/g1_feet"
        mat_cfg = sim_utils.RigidBodyMaterialCfg(
            static_friction=1.0,
            dynamic_friction=1.0,
            friction_combine_mode="max",
            restitution_combine_mode="max",
        )
        mat_cfg.func(mat_path, mat_cfg)
        bind_physics_material("/World/envs/env_0/Robot", mat_path)
        print("[G1Robot] high-friction physics material bound to robot", flush=True)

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
        # A hard band cut is a step disturbance the policy survives only ~70%
        # of the time; ramp the wrench to zero instead so weight transfers to
        # the feet gradually and the policy tracks the slow drift.
        self._band_ramp_s = float(os.environ.get("BAND_RELEASE_RAMP_S", "3.0"))
        self._band_ramp_steps_total = None
        self._band_ramp_steps_left = None
        self._steps_since_first_cmd = None
        self._step_parity = 0
        self._last_pos_target = articulation.data.default_joint_pos.clone()
        # Optional external takeover of the arm joints (ARM_OVERRIDE_MODE):
        # replaces the policy's arm targets sim-side; lowstate still reports
        # the true arm state, as on hardware with an external arm controller.
        self._arm_override = ArmOverride.from_env(articulation)
        self._sim_time_acc = 0.0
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

        # Ground-truth odometry for closed-loop driving/testing (the agent's
        # nav stack used the same idea via extras.ros2.ground_truth_odom).
        from nav_msgs.msg import Odometry
        self._odom_pub = self._node.create_publisher(Odometry, "/sim/ground_truth_odom", 10)
        self._odom_msg = Odometry()
        self._odom_msg.header.frame_id = "odom"
        self._odom_msg.child_frame_id = "pelvis"

    @staticmethod
    def get_articulation_cfg() -> ArticulationCfg:
        from robot.g1.g1_cfg import G1_CYLINDER_MODEL_12_DEX_CFG
        return G1_CYLINDER_MODEL_12_DEX_CFG

    def get_sensors(self) -> list[SensorMount]:
        # SIM_NO_SENSORS=1: skip the lidar + RGBD render products. For video
        # capture runs they are pure render cost (each is an extra render
        # product per frame) and they bound the achievable real-time factor.
        if os.environ.get("SIM_NO_SENSORS") == "1":
            print("[G1Robot] SIM_NO_SENSORS=1 — no onboard sensors spawned", flush=True)
            return []
        # TODO: update sensor classes to derive frameSkipCount from rate_hz + render frequency
        from sensors.mid360.mid360 import Mid360Sensor
        from sensors.d435i.d435i import D435iSensor

        return [
            SensorMount(
                sensor=Mid360Sensor(rate_hz=10.0, topic="/livox/lidar", frame_id="mid360_scan_frame"),
                urdf_sensor_link="mid360_link",
            ),
            SensorMount(
                sensor=D435iSensor(rate_hz=50.0, topic_ns="/camera/camera", frame_id="camera_color_optical_frame"),
                urdf_sensor_link="d435_link",
            ),
        ]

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
            self._last_pos_target = pos_target.unsqueeze(0)
            if self._steps_since_first_cmd is None:
                self._steps_since_first_cmd = 0
        target = self._last_pos_target
        if self._arm_override is not None:
            # _last_pos_target stays the pure policy target so the blend
            # ramps against what the policy is actually commanding.
            target = self._arm_override.apply(target, self._sim_time_acc)
        self._articulation.set_joint_position_target(target)
        self._sim_time_acc += dt

        if self._band.enabled and self._band_ramp_steps_left is None:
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
                self._band_ramp_steps_total = max(1, int(round(self._band_ramp_s / dt)))
                self._band_ramp_steps_left = self._band_ramp_steps_total
                print(f"[G1Robot] elastic band release triggered ({release}) — "
                      f"ramping to zero over {self._band_ramp_s}s sim", flush=True)

        if self._band.enabled:
            root_pos = self._articulation.data.root_pos_w[0]
            root_quat = self._articulation.data.root_quat_w[0]
            root_lin_vel = self._articulation.data.root_lin_vel_w[0]
            root_ang_vel = self._articulation.data.root_ang_vel_w[0]
            # compute_wrench works in world-frame quantities; apply in world
            # frame too (default is_global=False applies in the LINK frame,
            # wrong once the base rotates away from identity).
            wrench = self._band.compute_wrench(root_pos, root_quat, root_lin_vel, root_ang_vel)
            if self._band_ramp_steps_left is not None:
                wrench = wrench * (self._band_ramp_steps_left / self._band_ramp_steps_total)
                self._band_ramp_steps_left -= 1
                if self._band_ramp_steps_left <= 0:
                    self._band.enabled = False
                    wrench = wrench * 0.0
                    print("[G1Robot] elastic band RELEASED — robot is free", flush=True)
            self._articulation.set_external_force_and_torque(
                wrench[:, :3], wrench[:, 3:], body_ids=[0], is_global=True
            )

    def post_step(self, step_count: int, physics_dt: float, sim_time: float):
        from isaaclab.utils.math import quat_apply_inverse

        art = self._articulation
        joint_pos = art.data.joint_pos[0].cpu().tolist()
        joint_vel = art.data.joint_vel[0].cpu().tolist()
        joint_torque = (
            art.data.applied_torque[0].cpu().tolist()
            if hasattr(art.data, "applied_torque") and art.data.applied_torque is not None
            else [0.0] * art.num_joints
        )
        root_quat = art.data.root_quat_w[0].cpu().tolist()
        # A real IMU reports BODY-frame angular rates. World-frame rates only
        # coincide near identity heading — feeding them to the policy is why
        # straight walking was stable but every turn fell once yaw built up.
        root_ang_vel = art.data.root_ang_vel_b[0].cpu().tolist()
        torso_quat_t = art.data.body_quat_w[0, self._torso_body_idx]
        torso_quat = torso_quat_t.cpu().tolist()
        torso_ang_vel = quat_apply_inverse(
            torso_quat_t.unsqueeze(0),
            art.data.body_ang_vel_w[0, self._torso_body_idx].unsqueeze(0),
        )[0].cpu().tolist()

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

        root_pos = art.data.root_pos_w[0].cpu().tolist()
        o = self._odom_msg
        o.header.stamp.sec = int(sim_time)
        o.header.stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
        o.pose.pose.position.x = root_pos[0]
        o.pose.pose.position.y = root_pos[1]
        o.pose.pose.position.z = root_pos[2]
        o.pose.pose.orientation.w = root_quat[0]
        o.pose.pose.orientation.x = root_quat[1]
        o.pose.pose.orientation.y = root_quat[2]
        o.pose.pose.orientation.z = root_quat[3]
        self._odom_pub.publish(o)

        self.publish_joint_states(sim_time)
