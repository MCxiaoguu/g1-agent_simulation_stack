# SONIC sim bridge — Isaac Sim impersonates GEAR-SONIC

Sim-side deliverable for the SONIC fundamental change (design: `docs/2026-06-01-sonic-integration-design.md`).
On the **agent** side, lerobot/ZMQ are replaced by NVIDIA GEAR-SONIC whole-body control:
the agent's `MotionModeManager` publishes high-level commands on a ROS 2 topic and SONIC's
C++ deploy turns them into 50 Hz whole-body motor commands + publishes robot state.

This change makes **Isaac Sim a drop-in for "SONIC deploy + robot hardware"** as seen by the
unmodified agent. The sim subscribes to the same command topic SONIC subscribes to and
publishes the same state topic SONIC publishes — so the agent hooks to the sim exactly as it
hooks to the real SONIC deploy, with **no change to `g1-agent`**.

## The two-topic contract (ground truth)

Confirmed from the agent's real code (`g1-agent` `feat/sonic-integration`:
`g1_motion_modes/manager_node.py`, `sonic_state_bridge.py`) **and** NVIDIA's C++ source
(`NVlabs/GR00T-WholeBodyControl` `gear_sonic_deploy/.../ros2_{input,output}_handler.hpp`).
Both topics are `std_msgs/ByteMultiArray` carrying a **msgpack** map.

| Topic | Dir | Who | Payload |
|---|---|---|---|
| `ControlPolicy/upper_body_pose` | agent → sim | sim **subscribes** | `navigate_cmd:[vx,vy,wz]`, `base_height_command`, `locomotion_mode`, optional `wrist_pose[14]`, `left/right_hand_joint[7]` |
| `G1Env/env_state_act` | sim → agent | sim **publishes** | `control_loop_type,'cpp'`, `index`, `ros_timestamp`, `base_quat[4]`, `base_ang_vel[3]`, `body_torso_quat[4]`, `body_torso_ang_vel[3]`, `body_q[29]`, `body_dq[29]`, `last_action[29]`, `left/right_hand_q[7]`, `left/right_hand_dq[7]`, `last_left/right_hand_action[7]`, `token_state[]` |

The agent's `sonic_state_bridge` consumes `env_state_act.body_q` (+ `body_dq`) and republishes
`sensor_msgs/JointState` on `/joint_states` → `robot_state_publisher` → TF. **The sim does not
publish `/joint_states`** (the agent owns it); it publishes `env_state_act` and the sensors.

### `body_q` joint order (critical)
`body_q`/`body_dq`/`last_action` are the **29-DoF G1 order** (legs 0–11, waist 12–14, L-arm
15–21, R-arm 22–28) — `bridge/g1_constants.py:G1_29_JOINT_NAMES`, identical to the agent's
`G1_JOINT_NAMES` and SONIC's MuJoCo order. The sim remaps Isaac-Lab joint order → this canonical
order by **name**; joints absent from the sim USD (e.g. the 3 waist DoF when `g1.usd` has a
single torso joint) are reported `0.0`.

### `ByteMultiArray.data` encoding (the gotcha)
rosidl's rclpy setter requires each `.data` element to be a single-byte `bytes`. The design
doc / agent's `manager_node` line `msg.data = list(msgpack.packb(payload))` (a list of **ints**)
is **rejected** by Isaac Sim's rclpy (verified in-container). The sim therefore:
- **encodes** `msg.data = [bytes([b]) for b in packed]`
- **decodes** `b"".join(msg.data)` (robustly: also accepts int/array/bytes forms)

The DDS wire is the same octet sequence regardless of which rclpy build set it, so this
interoperates across the sim (Isaac internal humble rclpy) and agent (system humble) containers.

## What changed in this repo

| File | Change |
|---|---|
| `src/robot/g1.py` | **NEW** SONIC path: subscribe `upper_body_pose`, drive root from `navigate_cmd`, publish `env_state_act`. ROS 2 only — no ZMQ/DDS. |
| `src/robot/g1_zmq.py` | The old `g1.py`, renamed. Legacy ZMQ/DDS + `cmd_vel` bridge; still the path for **G1-D AGV** and lerobot. |
| `src/ros2/sonic_io.py` | **NEW** `SonicBridge` rclpy node (sub + pub + non-blocking `poll()`). |
| `src/bridge/sonic_payload.py` | **NEW** Kit-free msgpack pack/unpack + ByteMultiArray encode/decode. |
| `src/bridge/g1_constants.py` | + `G1_29_JOINT_NAMES`. |
| `src/ros2/config.py` | + `SonicConfig` (`extras.sonic`). |
| `src/cli.py` | `serve` selects bridge via `extras.bridge` (`sonic` default, `zmq` legacy). |
| `configs/scenes/serve_g1_sonic.yaml` | **NEW** SONIC serve config. |
| `scripts/sonic_test_pub.py` | **NEW** standalone tester (publish `upper_body_pose`, watch `env_state_act` + odom). |
| `pyproject.toml` | + `msgpack` dependency. |

## Locomotion model (faithful vs. simplified)
There is **no 42M-param walking policy in the sim**. `navigate_cmd` drives the floating root
velocity — the documented kinematic-glide shortcut already used by the legacy `cmd_vel` path
(gravity off, joints hold their default pose, the lidar/odom move so the agent's SLAM + nav
close the loop). `base_height_command` glides the root height (squat approximation, relative to
the nominal 0.78). Faithful whole-body policy-walk with an actuated 29-DoF USD is a follow-up;
it is **not needed** for the agent's nav-stack loop, which observes motion via odom + lidar.

`extras.sonic.command_timeout_s` (default 1.0 s) mirrors SONIC's `ControlGoalMsg` timeout:
if the agent stops publishing, the glide stops.

## Running

```bash
# In the sim container (bind-mounts this repo). msgpack is already in kit python (1.1.x);
# if a rebuild drops it: /workspace/isaaclab/isaaclab.sh -p -m pip install msgpack
bash scripts/run_sim_serve.sh --config configs/scenes/serve_g1_sonic.yaml
```

The agent side launches unchanged (`g1_agent_sim.launch.py` → `motion_mode_manager` +
`sonic_state_bridge`). Both containers must share `ROS_DOMAIN_ID=0` +
`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (compose already pins this).

## Testing (no g1-agent changes)

`scripts/sonic_test_pub.py` impersonates the agent's command source. Copy it into a container
(e.g. `docker cp scripts/sonic_test_pub.py <ctr>:/tmp/`) and run on the same ROS domain as the sim:

```bash
python3 /tmp/sonic_test_pub.py --vx 0.5 --duration 8     # walk forward; prints odom moved=…m
python3 /tmp/sonic_test_pub.py --wz 0.4 --duration 6     # turn in place
python3 /tmp/sonic_test_pub.py --listen-only             # just watch env_state_act
```

It publishes the exact `upper_body_pose` payload, subscribes to `env_state_act` (verifying the
new topic + schema) and `/rtabmap/odom`, and prints `WALKED` if the root advanced. A full-stack
test instead runs the agent's real `motion_mode_manager` + `sonic_state_bridge` and activates a
`navigate_to_point` goal.

## Open items / risks
- **Agent publisher encoding**: `manager_node._publish_to_sonic` uses the `list(packb)` form.
  If the agent's rclpy is strict it would raise on publish (a `g1-agent` bug, not ours). The sim
  decodes robustly; if the live link shows nothing on `upper_body_pose`, check the agent's rclpy.
- **`upper_body_pose` rate/QoS**: NVIDIA's C++ sub is depth=1; the agent publishes depth=10
  reliable; rate is ~20–50 Hz. The sim subscribes RELIABLE depth=10 (compatible) and always
  streams `env_state_act` regardless of command rate.
- **`WBCPolicy/robot_config`**: SONIC also latches this once. The current agent does **not**
  consume it, so the sim skips it by default (`extras.sonic.publish_robot_config` to enable).
- **Upper-body `wrist_pose`/hands**: accepted but not actuated in v1 (no IK); `navigate_cmd` +
  `base_height` are the functional path.
