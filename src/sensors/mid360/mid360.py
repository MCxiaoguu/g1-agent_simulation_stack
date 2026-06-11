from __future__ import annotations

import os
import shutil

import omni.kit.commands
import omni.replicator.core as rep
from pxr import Gf

from sensors.sensor import Sensor

_PROFILE_JSON = os.path.join(os.path.dirname(__file__), "Mid360.json")
_ISAAC_LIDAR_DIR = "/isaac-sim/exts/isaacsim.sensors.rtx/data/lidar_configs"

# Render impulse fires at 50Hz. frameSkipCount=N skips N frames between publishes.
# 50Hz / (4+1) = 10Hz
_FRAME_SKIP = 4


class Mid360Sensor(Sensor):
    """Livox Mid-360 RTX lidar sensor."""

    def __init__(self, rate_hz: float = 10.0, topic: str = "/livox/lidar", frame_id: str = "mid360_link"):
        self.rate_hz = rate_hz
        self.topic = topic
        self.frame_id = frame_id
        self._render_product_path: str | None = None

    def spawn(self, link_prim_path: str):
        dest = os.path.join(_ISAAC_LIDAR_DIR, "Mid360.json")
        shutil.copy2(_PROFILE_JSON, dest)

        ok, sensor = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="/mid360",
            parent=link_prim_path,
            config="Mid360",
            translation=Gf.Vec3d(0, 0, 0),
            # RTX lidar emits along +Z. Real Mid-360 is mounted inverted (dome down).
            # 180° around X flips +Z to -Z so scan goes downward.
            orientation=Gf.Quatd(0, 1, 0, 0),
        )
        if not ok or sensor is None:
            raise RuntimeError(f"IsaacSensorCreateRtxLidar failed (parent={link_prim_path!r})")

        render_product = rep.create.render_product(sensor.GetPath(), [1, 1], name="mid360_rp")
        self._render_product_path = render_product.path
        print(f"[mid360] prim={sensor.GetPath()} render_product={self._render_product_path}")

    def get_omnigraph_nodes(self) -> tuple[list, list, list]:
        create_nodes = [
            ("Lidar", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
        ]
        connect = [
            ("OnImpulse.outputs:execOut", "Lidar.inputs:execIn"),
            ("Context.outputs:context", "Lidar.inputs:context"),
        ]
        set_values = [
            ("Lidar.inputs:topicName", self.topic),
            ("Lidar.inputs:frameId", self.frame_id),
            ("Lidar.inputs:type", "point_cloud"),
            ("Lidar.inputs:fullScan", True),
            ("Lidar.inputs:renderProductPath", self._render_product_path),
            ("Lidar.inputs:frameSkipCount", _FRAME_SKIP),
        ]
        return create_nodes, connect, set_values
