from __future__ import annotations

import omni.replicator.core as rep
import omni.usd
from pxr import Gf, UsdGeom

from sensors.sensor import Sensor


class D435iSensor(Sensor):
    """Intel RealSense D435i RGB-D camera sensor."""

    def __init__(
        self,
        rate_hz: float = 50.0,
        topic_ns: str = "/camera/camera",
        frame_id: str = "camera_color_optical_frame",
        width: int = 640,
        height: int = 480,
    ):
        self.rate_hz = rate_hz
        self.topic_ns = topic_ns
        self.frame_id = frame_id
        self.width = width
        self.height = height
        self._render_product_path: str | None = None

    def spawn(self, link_prim_path: str):
        stage = omni.usd.get_context().get_stage()
        cam_path = f"{link_prim_path}/d435_camera"

        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.CreateFocalLengthAttr(15.25)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(15.7)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0))

        # d435_link +X is the look direction (ROS body convention).
        # USD cameras look down -Z. Apply rotation from ROS body to USD camera frame.
        xform = UsdGeom.Xformable(cam.GetPrim())
        xform.ClearXformOpOrder()
        xform.AddOrientOp().Set(Gf.Quatf(0.5, 0.5, -0.5, -0.5))

        render_product = rep.create.render_product(cam_path, (self.width, self.height), name="d435_rp")
        self._render_product_path = render_product.path
        print(f"[d435i] prim={cam_path} render_product={self._render_product_path}")

    def get_omnigraph_nodes(self) -> tuple[list, list, list]:
        ns = self.topic_ns
        fid = self.frame_id
        rp = self._render_product_path

        create_nodes = [
            ("CamRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ("CamDepth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ("CamInfo", "isaacsim.ros2.bridge.ROS2CameraHelper"),
        ]
        connect = [
            ("OnImpulse.outputs:execOut", "CamRgb.inputs:execIn"),
            ("OnImpulse.outputs:execOut", "CamDepth.inputs:execIn"),
            ("OnImpulse.outputs:execOut", "CamInfo.inputs:execIn"),
            ("Context.outputs:context", "CamRgb.inputs:context"),
            ("Context.outputs:context", "CamDepth.inputs:context"),
            ("Context.outputs:context", "CamInfo.inputs:context"),
        ]
        set_values = [
            ("CamRgb.inputs:renderProductPath", rp),
            ("CamRgb.inputs:type", "rgb"),
            ("CamRgb.inputs:topicName", f"{ns}/color/image_raw"),
            ("CamRgb.inputs:frameId", fid),
            ("CamDepth.inputs:renderProductPath", rp),
            ("CamDepth.inputs:type", "depth"),
            ("CamDepth.inputs:topicName", f"{ns}/aligned_depth_to_color/image_raw"),
            ("CamDepth.inputs:frameId", fid),
            ("CamInfo.inputs:renderProductPath", rp),
            ("CamInfo.inputs:type", "camera_info"),
            ("CamInfo.inputs:topicName", f"{ns}/color/camera_info"),
            ("CamInfo.inputs:frameId", fid),
        ]
        return create_nodes, connect, set_values
