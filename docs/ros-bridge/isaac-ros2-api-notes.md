# Isaac Sim 4.5 ROS 2 Bridge — in-container verified API notes

Authority for `simulation_platform/ros2/`. Verified by `test/sim_checks/ros2_api_probe.py`
in the `sim-platform` container on 2026-06-01 (Isaac Sim 4.5 / Isaac Lab v2.1.1).

## The load-bearing gotcha — `LD_LIBRARY_PATH` (the #187 issue)
`enable_extension("isaacsim.ros2.bridge")` returns **True** but registers **zero**
OmniGraph nodes and `rclpy` won't import **unless** the bridge's internal ROS 2 libs are
on `LD_LIBRARY_PATH`:

```
/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib
```

- Isaac 4.5 ships ROS 2 **Humble** internally, built for **cpython-310** (so Isaac's
  Python is 3.10). Internal rclpy: `/isaac-sim/exts/isaacsim.ros2.bridge/humble/rclpy`.
- `ROS_DISTRO` is **empty** in the container and must stay so — do NOT `source
  /opt/ros/humble` for the sim process (system Humble would ABI-clash with Isaac's libs).
- `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (compose) — matches the agent so topics+services
  cross containers; the internal `humble/lib` has `librmw_fastrtps_cpp.so`.
- Fix is applied by **`scripts/run_sim_serve.sh`** (exports the lib path, then runs
  `serve`). With it set, the re-probe registered all node types + imported rclpy.

## Verified OmniGraph node-type strings (all create-OK with the lib path set)
| key | type string |
|---|---|
| OnImpulseEvent | `omni.graph.action.OnImpulseEvent` |
| ROS2Context | `isaacsim.ros2.bridge.ROS2Context` |
| IsaacReadSimulationTime | `isaacsim.core.nodes.IsaacReadSimulationTime` |
| ROS2PublishClock | `isaacsim.ros2.bridge.ROS2PublishClock` |
| ROS2PublishJointState | `isaacsim.ros2.bridge.ROS2PublishJointState` |
| ROS2SubscribeJointState | `isaacsim.ros2.bridge.ROS2SubscribeJointState` |
| IsaacSimulationGate | `isaacsim.core.nodes.IsaacSimulationGate` |
| ROS2RtxLidarHelper | `isaacsim.ros2.bridge.ROS2RtxLidarHelper` |
| ROS2CameraHelper | `isaacsim.ros2.bridge.ROS2CameraHelper` |
| IsaacCreateRenderProduct | `isaacsim.core.nodes.IsaacCreateRenderProduct` |
| ROS2PublishTransformTree | `isaacsim.ros2.bridge.ROS2PublishTransformTree` |
| ROS2PublishOdometry | `isaacsim.ros2.bridge.ROS2PublishOdometry` |

(All names match the 5.1 docs — no 4.5 divergence.)

## RTX LiDAR config
No Livox/Unitree profile ships with 4.5. Available vendors: Ouster (OS0/OS1/OS2),
SICK, HESAI, NVIDIA (`Debug_Rotary`, `Simple_Example_Solid_State`). Chosen:
**`OS0_REV7_128ch10hz512res`** — a dense 360°×90°, 10 Hz cloud, well-suited to rtabmap
ICP odometry + costmaps. The agent only cares that `/livox/lidar` is `PointCloud2` in
`mid360_link`, which the `ROS2RtxLidarHelper` (type `point_cloud`) provides.

## Cross-container env (from docker-compose.yml — do not undo)
Both `sim` and `agent`: `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
`FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds_udp.xml` (UDP-only, SHM off under ipc:host),
`ROS_DOMAIN_ID=0`, `network_mode: host`.
