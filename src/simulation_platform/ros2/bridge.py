"""In-process Isaac ROS 2 sensor bridge, v1a = clock + joint_states + RTX LiDAR.

Hybrid by necessity:
  - OmniGraph publishers (C++ bridge) for /clock and the RTX LiDAR PointCloud2 — fired
    once per sim.step() via an OnImpulseEvent pulse.
  - rclpy for /joint_states — the OmniGraph ROS2PublishJointState node reads garbage
    (empty names, uninitialized positions) because Isaac Lab owns the articulation; we
    instead publish the values Isaac Lab already gives us (robot.joint_names +
    robot.data.joint_pos), which are correct.

Construct AFTER enable_extension('isaacsim.ros2.bridge') (g1.py does this post-boot;
scripts/run_sim_serve.sh puts .../isaacsim.ros2.bridge/humble/lib on LD_LIBRARY_PATH so
the bridge nodes register and rclpy imports). Node-type strings validated in-container
(docs/ros-bridge/isaac-ros2-api-notes.md).
"""

from __future__ import annotations

import math

import omni.graph.core as og
import omni.kit.commands
import omni.replicator.core as rep
import rclpy
from pxr import Gf
from rclpy.node import Node
from sensor_msgs.msg import JointState

from simulation_platform.ros2.config import Ros2Config

_GRAPH = "/ROS2_Bridge"


def _pitch_quat(pitch: float) -> tuple[float, float, float, float]:
    h = pitch / 2.0
    return (math.cos(h), 0.0, math.sin(h), 0.0)  # (w, x, y, z) about +Y


class Ros2SensorBridge:
    def __init__(self, cfg: Ros2Config, articulation_prim: str, physics_dt: float):
        self._cfg = cfg
        keys = og.Controller.Keys

        # --- OmniGraph: clock (+ lidar) ---
        create_nodes = [
            ("OnImpulse", "omni.graph.action.OnImpulseEvent"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("ReadTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ]
        connect = [
            ("OnImpulse.outputs:execOut", "Clock.inputs:execIn"),
            ("Context.outputs:context", "Clock.inputs:context"),
            ("ReadTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
        ]
        set_values = [
            ("Context.inputs:domain_id", cfg.domain_id),
            ("Context.inputs:useDomainIDEnvVar", False),
            ("Clock.inputs:topicName", cfg.clock_topic),
        ]

        lidar_rp = None
        lidar_div = 0
        if cfg.lidar is not None:
            lidar_rp = self._create_lidar(cfg)
            lidar_div = max(1, round((1.0 / physics_dt) / max(1.0, cfg.lidar.rate_hz)))
            create_nodes += [
                ("LidarGate", "isaacsim.core.nodes.IsaacSimulationGate"),
                ("Lidar", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
            ]
            connect += [
                ("OnImpulse.outputs:execOut", "LidarGate.inputs:execIn"),
                ("LidarGate.outputs:execOut", "Lidar.inputs:execIn"),
                ("Context.outputs:context", "Lidar.inputs:context"),
            ]
            set_values += [
                ("LidarGate.inputs:step", lidar_div),
                ("Lidar.inputs:topicName", cfg.lidar.topic),
                ("Lidar.inputs:frameId", cfg.lidar.frame_id),
                ("Lidar.inputs:type", "point_cloud"),
                ("Lidar.inputs:renderProductPath", lidar_rp),
            ]

        og.Controller.edit(
            {"graph_path": _GRAPH, "evaluator_name": "execution"},
            {keys.CREATE_NODES: create_nodes, keys.CONNECT: connect, keys.SET_VALUES: set_values},
        )
        self._impulse_attr = og.Controller.attribute(f"{_GRAPH}/OnImpulse.state:enableImpulse")

        # --- rclpy: /joint_states ---
        if not rclpy.ok():
            rclpy.init()
        self._node: Node = rclpy.create_node("sim_ros2_bridge")
        self._js_pub = self._node.create_publisher(JointState, cfg.joint_states_topic, 10)
        self._js_msg = JointState()

        msg = f"[ros2] graph ready: clock={cfg.clock_topic} joint_states={cfg.joint_states_topic}(rclpy)"
        if lidar_rp:
            msg += f" lidar={cfg.lidar.topic} (gate step={lidar_div})"
        print(msg, flush=True)

    def _create_lidar(self, cfg: Ros2Config) -> str:
        lcfg = cfg.lidar
        qw, qx, qy, qz = _pitch_quat(lcfg.rotation_pitch)
        ok, sensor = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="/mid360",
            parent=lcfg.parent,
            config=lcfg.config,
            translation=Gf.Vec3d(*[float(v) for v in lcfg.translation]),
            orientation=Gf.Quatd(qw, qx, qy, qz),
        )
        if not ok or sensor is None:
            raise RuntimeError(
                f"IsaacSensorCreateRtxLidar failed (config={lcfg.config!r}, parent={lcfg.parent!r})"
            )
        render_product = rep.create.render_product(sensor.GetPath(), [1, 1], name="mid360_rp")
        print(f"[ros2] RTX lidar prim={sensor.GetPath()} render_product={render_product.path}", flush=True)
        return render_product.path

    def tick(self) -> None:
        """Fire the OmniGraph publishers (clock + lidar). Call every sim.step()."""
        og.Controller.set(self._impulse_attr, True)

    def publish_joint_states(self, names, positions, velocities, stamp_sec: float) -> None:
        """Publish /joint_states from Isaac Lab's articulation state (correct names+values),
        stamped with sim time so it lines up with /clock under use_sim_time."""
        m = self._js_msg
        m.header.stamp.sec = int(stamp_sec)
        m.header.stamp.nanosec = int((stamp_sec - int(stamp_sec)) * 1e9)
        m.name = list(names)
        m.position = [float(p) for p in positions]
        m.velocity = [float(v) for v in velocities]
        self._js_pub.publish(m)

    def shutdown(self) -> None:
        self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[ros2] shutdown", flush=True)
