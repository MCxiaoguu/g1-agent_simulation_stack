"""Stage-0 de-risk probe: validate the Isaac (4.5) ROS 2 bridge OmniGraph API.

Boots Kit headless, enables isaacsim.ros2.bridge, then *creates* each candidate
OmniGraph node type (the real validity test — an unregistered type raises), imports
rclpy, and locates RTX LiDAR config files. Run:

    docker compose exec -T sim bash -lc \
      'cd /workareas/simulation-platform && /workspace/isaaclab/isaaclab.sh -p test/sim_checks/ros2_api_probe.py'
"""

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension

print("ENABLE isaacsim.ros2.bridge ->", enable_extension("isaacsim.ros2.bridge"), flush=True)
for _ in range(5):
    app.update()

import glob

import omni.graph.core as og

NODE_TYPES = {
    "on_impulse": "omni.graph.action.OnImpulseEvent",
    "context": "isaacsim.ros2.bridge.ROS2Context",
    "read_time": "isaacsim.core.nodes.IsaacReadSimulationTime",
    "clock": "isaacsim.ros2.bridge.ROS2PublishClock",
    "joint_state": "isaacsim.ros2.bridge.ROS2PublishJointState",
    "sub_joint_state": "isaacsim.ros2.bridge.ROS2SubscribeJointState",
    "gate": "isaacsim.core.nodes.IsaacSimulationGate",
    "rtx_lidar": "isaacsim.ros2.bridge.ROS2RtxLidarHelper",
    "camera_helper": "isaacsim.ros2.bridge.ROS2CameraHelper",
    "create_render_product": "isaacsim.core.nodes.IsaacCreateRenderProduct",
    "publish_tf": "isaacsim.ros2.bridge.ROS2PublishTransformTree",
    "publish_odom": "isaacsim.ros2.bridge.ROS2PublishOdometry",
}

for key, ntype in NODE_TYPES.items():
    try:
        og.Controller.edit(
            {"graph_path": f"/probe_{key}", "evaluator_name": "execution"},
            {og.Controller.Keys.CREATE_NODES: [("n", ntype)]},
        )
        print("NODE OK  ", key, "=", ntype, flush=True)
    except Exception as e:  # noqa: BLE001 - probe wants every failure surfaced
        print("NODE FAIL", key, "=", ntype, "::", repr(e)[:160], flush=True)

try:
    import rclpy

    print("RCLPY OK", rclpy.__file__, flush=True)
except Exception as e:  # noqa: BLE001
    print("RCLPY FAIL", repr(e)[:200], flush=True)

found = set()
for pat in (
    "/workspace/isaaclab/_isaac_sim/exts/*rtx*/**/*.json",
    "/workspace/isaaclab/_isaac_sim/exts/*sensors*/**/*.json",
):
    for c in glob.glob(pat, recursive=True):
        lc = c.lower()
        if any(k in lc for k in ("idar", "mid360", "unitree", "velo", "ouster", "_l1")):
            found.add(c)
for c in sorted(found)[:40]:
    print("LIDARCFG", c, flush=True)

print("PROBE DONE", flush=True)
app.close()
