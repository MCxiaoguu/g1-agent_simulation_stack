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

import cv2
import omni.graph.core as og
import omni.kit.app
import omni.kit.commands
import omni.replicator.core as rep
import omni.usd
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from pxr import Gf, UsdGeom
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage  # tf2_ros isn't in Isaac's internal libs; /tf is just this

from ros2.config import Ros2Config

_GRAPH = "/ROS2_Bridge"


def _pitch_quat(pitch: float) -> tuple[float, float, float, float]:
    h = pitch / 2.0
    return (math.cos(h), 0.0, math.sin(h), 0.0)  # (w, x, y, z) about +Y


class Ros2SensorBridge:
    def __init__(self, cfg: Ros2Config, articulation_prim: str, physics_dt: float):
        self._cfg = cfg
        keys = og.Controller.Keys

        # --- OmniGraph: clock (optional) + lidar ---
        create_nodes = [
            ("OnImpulse", "omni.graph.action.OnImpulseEvent"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ]
        connect = []
        set_values = [
            ("Context.inputs:domain_id", cfg.domain_id),
            ("Context.inputs:useDomainIDEnvVar", False),
        ]
        if cfg.enable_clock:
            create_nodes += [
                ("ReadTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ]
            connect += [
                ("OnImpulse.outputs:execOut", "Clock.inputs:execIn"),
                ("Context.outputs:context", "Clock.inputs:context"),
                ("ReadTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
            ]
            set_values += [("Clock.inputs:topicName", cfg.clock_topic)]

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
                ("Lidar.inputs:fullScan", True),  # one full rotation per msg (icp needs overlap)
                ("Lidar.inputs:renderProductPath", lidar_rp),
            ]

        cam_rp = None
        if cfg.camera is not None and cfg.camera.enable:
            cam_rp = self._create_camera(cfg)
            cam_div = max(1, round((1.0 / physics_dt) / max(1.0, cfg.camera.rate_hz)))
            ns = cfg.camera.topic_ns
            fid = cfg.camera.frame_id
            create_nodes += [
                ("CamGate", "isaacsim.core.nodes.IsaacSimulationGate"),
                ("CamRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("CamDepth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("CamInfo", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ]
            connect += [
                ("OnImpulse.outputs:execOut", "CamGate.inputs:execIn"),
                ("CamGate.outputs:execOut", "CamRgb.inputs:execIn"),
                ("CamGate.outputs:execOut", "CamDepth.inputs:execIn"),
                ("CamGate.outputs:execOut", "CamInfo.inputs:execIn"),
                ("Context.outputs:context", "CamRgb.inputs:context"),
                ("Context.outputs:context", "CamDepth.inputs:context"),
                ("Context.outputs:context", "CamInfo.inputs:context"),
            ]
            set_values += [
                ("CamGate.inputs:step", cam_div),
                ("CamRgb.inputs:renderProductPath", cam_rp),
                ("CamRgb.inputs:type", "rgb"),
                ("CamRgb.inputs:topicName", f"{ns}/color/image_raw"),
                ("CamRgb.inputs:frameId", fid),
                ("CamDepth.inputs:renderProductPath", cam_rp),
                ("CamDepth.inputs:type", "depth"),
                ("CamDepth.inputs:topicName", f"{ns}/aligned_depth_to_color/image_raw"),
                ("CamDepth.inputs:frameId", fid),
                ("CamInfo.inputs:renderProductPath", cam_rp),
                ("CamInfo.inputs:type", "camera_info"),
                ("CamInfo.inputs:topicName", f"{ns}/color/camera_info"),
                ("CamInfo.inputs:frameId", fid),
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

        # --- rclpy: ground-truth odometry (drop-in for icp_odometry) ---
        self._gt_odom = bool(cfg.ground_truth_odom)
        if self._gt_odom:
            self._odom_frame = cfg.odom_frame
            self._base_frame = cfg.base_frame
            self._odom_pub = self._node.create_publisher(Odometry, cfg.odom_topic, 10)
            self._odom_msg = Odometry()
            self._odom_msg.header.frame_id = self._odom_frame
            self._odom_msg.child_frame_id = self._base_frame
            self._tf_pub = self._node.create_publisher(TFMessage, "/tf", 10)
            self._tf_message = TFMessage()
            self._tf_msg = TransformStamped()
            self._tf_msg.header.frame_id = self._odom_frame
            self._tf_msg.child_frame_id = self._base_frame
            self._tf_message.transforms = [self._tf_msg]

        msg = f"[ros2] graph ready: clock={cfg.clock_topic} joint_states={cfg.joint_states_topic}(rclpy)"
        if self._gt_odom:
            msg += f" gt_odom={cfg.odom_topic}+TF({cfg.odom_frame}->{cfg.base_frame})"
        if lidar_rp:
            msg += f" lidar={cfg.lidar.topic} (gate step={lidar_div})"
        if cam_rp:
            msg += f" camera={cfg.camera.topic_ns}/*"
        print(msg, flush=True)

    def _create_lidar(self, cfg: Ros2Config) -> str:
        lcfg = cfg.lidar
        if getattr(lcfg, "urdf_path", ""):
            from ros2.urdf import link_transform
            (tx, ty, tz), (qw, qx, qy, qz) = link_transform(
                lcfg.urdf_path, lcfg.urdf_base_link, lcfg.urdf_sensor_link)
            print(f"[ros2] lidar mount DERIVED from URDF {lcfg.urdf_base_link}->"
                  f"{lcfg.urdf_sensor_link}: t=({tx:.4f},{ty:.4f},{tz:.4f}) "
                  f"q_wxyz=({qw:.4f},{qx:.4f},{qy:.4f},{qz:.4f})", flush=True)
        else:
            tx, ty, tz = (float(v) for v in lcfg.translation)
            qw, qx, qy, qz = _pitch_quat(lcfg.rotation_pitch)
        # Pass the profile as an ABSOLUTE PATH: that creation route applies
        # IsaacRtxLidarSensorAPI to the sensor prim, which ROS2RtxLidarHelper
        # requires. (A bare profile NAME creates a plain Camera with no
        # applied schemas and the helper rejects it. The profile-reader
        # "<path>.json" errors this route logs are noise — it worked this way
        # on feat/ros2-sim-bridge.)
        import os
        config_path = os.path.abspath(os.path.join("configs", "lidar", f"{lcfg.config}.json"))
        if not os.path.isfile(config_path):
            config_path = lcfg.config
        ok, sensor = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="/mid360",
            parent=lcfg.parent,
            config=config_path,
            translation=Gf.Vec3d(tx, ty, tz),
            orientation=Gf.Quatd(qw, qx, qy, qz),
        )
        if not ok or sensor is None:
            raise RuntimeError(
                f"IsaacSensorCreateRtxLidar failed (config={lcfg.config!r}, parent={lcfg.parent!r})"
            )
        # ROS2RtxLidarHelper gates on HasAPI(IsaacRtxLidarSensorAPI), but in
        # this install the schema plugin is never registered with USD (HasAPI
        # then ASSERTS and the helper aborts every compute -> no /livox topic)
        # and the create command doesn't apply the API. Register + apply both
        # explicitly; the point cloud itself comes from the render-product
        # pipeline, the API is only the helper's marker.
        from pxr import Plug
        import omni.isaac.IsaacSensorSchema as IsaacSensorSchema
        # .../plugins/IsaacSensorSchema/omni/isaac/IsaacSensorSchema/__init__.py
        # -> .../plugins/IsaacSensorSchema/resources (the USD plugInfo root)
        schema_resources = os.path.abspath(
            os.path.join(os.path.dirname(IsaacSensorSchema.__file__), "..", "..", "..", "resources"))
        Plug.Registry().RegisterPlugins(schema_resources)
        stage = omni.usd.get_context().get_stage()
        lidar_prim = stage.GetPrimAtPath(str(sensor.GetPath()))
        if not lidar_prim.HasAPI(IsaacSensorSchema.IsaacRtxLidarSensorAPI):
            IsaacSensorSchema.IsaacRtxLidarSensorAPI.Apply(lidar_prim)
            print("[ros2] applied IsaacRtxLidarSensorAPI to lidar prim", flush=True)
        render_product = rep.create.render_product(sensor.GetPath(), [1, 1], name="mid360_rp")
        print(f"[ros2] RTX lidar prim={sensor.GetPath()} render_product={render_product.path}", flush=True)
        return render_product.path

    def _create_camera(self, cfg: Ros2Config) -> str:
        ccfg = cfg.camera
        stage = omni.usd.get_context().get_stage()
        cam_path = f"{cfg.lidar.parent}/d435"
        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.CreateFocalLengthAttr(15.25)
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(15.7)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0))
        xform = UsdGeom.Xformable(cam.GetPrim())
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in ccfg.translation]))
        # Look forward (+X) with +Z up; (w, x, y, z). Pitch refinement deferred to SLAM pass.
        xform.AddOrientOp().Set(Gf.Quatf(0.5, 0.5, -0.5, -0.5))
        render_product = rep.create.render_product(cam_path, (ccfg.width, ccfg.height), name="d435_rp")
        # Attach an rgb annotator on the SAME render product so the egocentric view can be
        # grabbed sim-side (no ROS/QoS), for headless video capture. Reads the buffer the
        # camera already renders each sim.render() -> ~no extra cost.
        self._cam_annot = rep.AnnotatorRegistry.get_annotator("rgb")
        self._cam_annot.attach([render_product])
        print(f"[ros2] camera prim={cam_path} render_product={render_product.path}", flush=True)
        return render_product.path

    def grab_camera_rgb(self):
        """Latest egocentric RGB frame (H,W,4 uint8) from the camera render product, or None
        if the camera isn't enabled / not yet rendered. Call after sim.render()."""
        annot = getattr(self, "_cam_annot", None)
        if annot is None:
            return None
        data = annot.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return None
        return data

    def record_frame(self, out_dir: str) -> bool:
        """Grab the egocentric RGB and write it as a sequential PNG into out_dir (headless
        video capture). Returns True if a frame was written. Call after sim.render()."""
        rgb = self.grab_camera_rgb()
        if rgb is None:
            return False
        n = getattr(self, "_rec_n", 0)
        cv2.imwrite(f"{out_dir}/{n:05d}.png", cv2.cvtColor(rgb[:, :, :3], cv2.COLOR_RGB2BGR))
        self._rec_n = n + 1
        return True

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

    def publish_odometry(self, pos, quat_wxyz, lin_vel_body, yaw_rate, stamp_sec: float) -> None:
        """Publish exact Odometry (`odom_topic`) + the odom->base TF from the sim's root
        state. pos=(x,y,z) world, quat_wxyz=(w,x,y,z) world orientation, lin_vel_body=
        (vx,vy) body-frame, yaw_rate=wz. Stamped with sim time (matches /clock). Replaces
        icp_odometry when `ground_truth_odom` is set."""
        if not self._gt_odom:
            return
        sec = int(stamp_sec)
        nsec = int((stamp_sec - sec) * 1e9)
        px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
        qw, qx, qy, qz = (float(quat_wxyz[0]), float(quat_wxyz[1]),
                          float(quat_wxyz[2]), float(quat_wxyz[3]))
        o = self._odom_msg
        o.header.stamp.sec = sec
        o.header.stamp.nanosec = nsec
        o.pose.pose.position.x = px
        o.pose.pose.position.y = py
        o.pose.pose.position.z = pz
        o.pose.pose.orientation.w = qw
        o.pose.pose.orientation.x = qx
        o.pose.pose.orientation.y = qy
        o.pose.pose.orientation.z = qz
        o.twist.twist.linear.x = float(lin_vel_body[0])
        o.twist.twist.linear.y = float(lin_vel_body[1])
        o.twist.twist.angular.z = float(yaw_rate)
        self._odom_pub.publish(o)

        t = self._tf_msg
        t.header.stamp.sec = sec
        t.header.stamp.nanosec = nsec
        t.transform.translation.x = px
        t.transform.translation.y = py
        t.transform.translation.z = pz
        t.transform.rotation.w = qw
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        self._tf_pub.publish(self._tf_message)

    def shutdown(self) -> None:
        self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[ros2] shutdown", flush=True)
