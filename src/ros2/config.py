"""Typed view over the `extras.ros2` config block.

Kit-free (no omni imports) so it imports cheaply and is unit-testable without the
simulator. Mount poses default to the agent URDF's pelvis->sensor transforms
(g1_29dof_with_hand_rev_1_0.urdf) so sim sensor data aligns with the agent's
robot_state_publisher TF.
"""

from __future__ import annotations

from dataclasses import dataclass, field

#TODO: change those hard-coded translation+pitch value into variable based. 
@dataclass
class LidarCfg:
    # Prim path the RTX lidar is parented under (mounted near the head/torso).
    parent: str = "/World/Robot"
    topic: str = "/livox/lidar"
    frame_id: str = "mid360_link"
    rate_hz: float = 10.0
    # pelvis->mid360_link from the URDF (xyz + pitch about Y).
    translation: tuple[float, float, float] = (0.0002835, 0.00003, 0.08618)
    rotation_pitch: float = 0.0401
    # Isaac RTX lidar config name. The real robot's sensor is a Livox Mid-360 (vertical FOV
    # -7deg..+52deg); no Livox profile ships with 4.5, so configs/lidar/Mid360.json provides one
    # (scripts/run_sim_serve.sh installs it into Isaac's lidar_configs root). A symmetric Ouster
    # profile (OS1 +/-22.5deg, OS0 +/-45deg) tilted to the robot's -40deg neck points almost
    # entirely at the FLOOR and never sees tall obstacles -> the occupancy map stays empty of them.
    # Mid-360's strong upward FOV (tilted -40deg -> world -47deg..+12deg) maps them. PointCloud2 either way.
    config: str = "Mid360"
    # Height the lidar sits above the parent prim's origin if mounting on the base
    # instead of a head link (overridable). Kept separate from translation so a
    # caller can raise it without recomputing the URDF offset.
    z_offset: float = 0.0
    # Derive the mount from the agent URDF's kinematic chain instead of the hard-coded
    # translation/rotation_pitch above (the #TODO). When urdf_path is set the sim parses it
    # and places the lidar at base_link->sensor_link — so it sits exactly where the real
    # robot's neck kinematics put it (no magic number). Empty -> use translation+rotation_pitch.
    urdf_path: str = ""
    urdf_base_link: str = "pelvis"
    urdf_sensor_link: str = "mid360_link"


@dataclass
class CameraCfg:
    enable: bool = False
    topic_ns: str = "/camera/camera"
    frame_id: str = "camera_color_optical_frame"
    width: int = 640
    height: int = 480
    rate_hz: float = 30.0
    # pelvis->d435_link from the URDF.
    translation: tuple[float, float, float] = (0.0576, 0.0175, 0.0999)
    rotation_pitch: float = 0.8308


@dataclass
class SonicConfig:
    """`extras.sonic` — the GEAR-SONIC whole-body-control ROS 2 bridge.

    When the `serve` command runs the SONIC path (robot/g1.py), the sim impersonates
    SONIC + robot: it subscribes to the agent's command topic and publishes robot
    state, both std_msgs/ByteMultiArray + msgpack. Sensors (lidar/camera/clock/odom/TF)
    still come from the Ros2SensorBridge (`extras.ros2`); only the command-in / state-out
    path changes versus the legacy ZMQ/DDS bridge.
    """
    upper_body_topic: str = "ControlPolicy/upper_body_pose"
    state_topic: str = "G1Env/env_state_act"
    robot_config_topic: str = "WBCPolicy/robot_config"
    # env_state_act publish rate (SONIC's control loop is 50 Hz).
    state_rate_hz: float = 50.0
    # Nominal pelvis height that base_height_command == this leaves the spawn z unchanged;
    # squat commands (lower base_height) glide the root down by the delta (kinematic approx).
    nominal_base_height: float = 0.78
    base_height_kp: float = 4.0
    # Hold the last navigate_cmd this long after the last message, then zero it (mirrors
    # SONIC's 1.0s ControlGoalMsg timeout so a stalled agent stops the glide).
    command_timeout_s: float = 1.0
    # Publish a latched WBCPolicy/robot_config once at startup. The current g1-agent does
    # not consume it; off by default. Enable if a config-gated consumer is added.
    publish_robot_config: bool = False
    # Also publish /joint_states directly from the sim (bypassing the agent's
    # sonic_state_bridge). Off = faithful (agent owns /joint_states from env_state_act);
    # on = handy for standalone sim testing without the agent stack.
    debug_joint_states: bool = False

    @classmethod
    def from_extras(cls, extras: dict | None) -> "SonicConfig":
        block = (extras or {}).get("sonic", {}) or {}
        fields = {f for f in cls().__dict__}
        return cls(**{k: v for k, v in block.items() if k in fields})


@dataclass
class Ros2Config:
    enable: bool = False
    domain_id: int = 0
    clock_topic: str = "/clock"
    joint_states_topic: str = "/joint_states"
    joint_states_rate_hz: float = 50.0
    # Ground-truth odometry. Lidar ICP (icp_odometry on the agent) under-constrains
    # horizontal translation on ground-dominated scans (~0.7x scale here) and is slow/
    # fragile under QEMU, so the robot overshoots nav goals. When enabled the sim
    # publishes exact Odometry (root pose + commanded body twist) on `odom_topic` plus
    # the odom->base TF, a drop-in for icp_odometry — the agent skips icp and rtabmap/
    # nav2point/dijkstra consume this. A sim-fidelity aid (real robot keeps icp); see
    # the agent launch `use_external_odom` arg.
    ground_truth_odom: bool = False
    odom_topic: str = "/rtabmap/odom"
    odom_frame: str = "odom"
    base_frame: str = "pelvis"
    lidar: LidarCfg = field(default_factory=LidarCfg)
    camera: CameraCfg = field(default_factory=CameraCfg)

    @classmethod
    def from_extras(cls, extras: dict | None) -> "Ros2Config":
        block = (extras or {}).get("ros2", {}) or {}
        lidar = LidarCfg(**{**LidarCfg().__dict__, **(block.get("lidar") or {})})
        camera = CameraCfg(**{**CameraCfg().__dict__, **(block.get("camera") or {})})
        top = {
            k: v
            for k, v in block.items()
            if k in {"enable", "domain_id", "clock_topic", "joint_states_topic",
                     "joint_states_rate_hz", "ground_truth_odom", "odom_topic",
                     "odom_frame", "base_frame"}
        }
        return cls(lidar=lidar, camera=camera, **top)
