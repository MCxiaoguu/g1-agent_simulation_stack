"""In-process Isaac ROS 2 sensor bridge (OmniGraph), v1a = clock + joint_states + RTX LiDAR.

Construct AFTER enable_extension('isaacsim.ros2.bridge') (g1.py does this post-boot;
scripts/run_sim_serve.sh puts .../isaacsim.ros2.bridge/humble/lib on LD_LIBRARY_PATH so
the bridge's nodes register). Publish-only: no rclpy node — just OmniGraph publishers
pulsed once per sim.step() via OnImpulseEvent. Node-type strings validated in-container
(docs/ros-bridge/isaac-ros2-api-notes.md).
"""

from __future__ import annotations

import math

import omni.graph.core as og
import omni.kit.commands
import omni.replicator.core as rep

from simulation_platform.ros2.config import Ros2Config

_GRAPH = "/ROS2_Bridge"


def _pitch_quat(pitch: float) -> tuple[float, float, float, float]:
    h = pitch / 2.0
    return (math.cos(h), 0.0, math.sin(h), 0.0)  # (w, x, y, z) about +Y


class Ros2SensorBridge:
    def __init__(self, cfg: Ros2Config, articulation_prim: str, physics_dt: float):
        self._cfg = cfg
        keys = og.Controller.Keys

        create_nodes = [
            ("OnImpulse", "omni.graph.action.OnImpulseEvent"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("ReadTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ("JointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
        ]
        connect = [
            ("OnImpulse.outputs:execOut", "Clock.inputs:execIn"),
            ("OnImpulse.outputs:execOut", "JointState.inputs:execIn"),
            ("Context.outputs:context", "Clock.inputs:context"),
            ("Context.outputs:context", "JointState.inputs:context"),
            ("ReadTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
            ("ReadTime.outputs:simulationTime", "JointState.inputs:timeStamp"),
        ]
        set_values = [
            ("Context.inputs:domain_id", cfg.domain_id),
            ("Context.inputs:useDomainIDEnvVar", False),
            ("Clock.inputs:topicName", cfg.clock_topic),
            ("JointState.inputs:topicName", cfg.joint_states_topic),
            ("JointState.inputs:targetPrim", [articulation_prim]),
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
        msg = f"[ros2] graph ready: clock={cfg.clock_topic} joint_states={cfg.joint_states_topic}"
        if lidar_rp:
            msg += f" lidar={cfg.lidar.topic} (gate step={lidar_div})"
        print(msg, flush=True)

    def _create_lidar(self, cfg: Ros2Config) -> str:
        lcfg = cfg.lidar
        ok, sensor = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="/mid360",
            parent=lcfg.parent,
            config=lcfg.config,
            translation=tuple(lcfg.translation),
            orientation=_pitch_quat(lcfg.rotation_pitch),
        )
        if not ok or sensor is None:
            raise RuntimeError(
                f"IsaacSensorCreateRtxLidar failed (config={lcfg.config!r}, parent={lcfg.parent!r})"
            )
        render_product = rep.create.render_product(sensor.GetPath(), [1, 1], name="mid360_rp")
        print(f"[ros2] RTX lidar prim={sensor.GetPath()} render_product={render_product.path}", flush=True)
        return render_product.path

    def tick(self) -> None:
        """Fire the publishers once. Call every sim.step() after robot.update()."""
        og.Controller.set(self._impulse_attr, True)

    def shutdown(self) -> None:
        print("[ros2] shutdown", flush=True)
