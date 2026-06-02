# Running the ROS 2 sim bridge (sim ⇄ g1-agent, cross-container)

Bring the unmodified g1-agent nav stack up against Isaac Sim, with the robot moving.
Both containers run via `docker-compose.yml` (host network, `rmw_fastrtps_cpp` + UDP-only
profile, `ROS_DOMAIN_ID=0`).

## 1. Start the containers
```bash
docker compose up -d            # sim-platform (Isaac Sim) + g1-agent (ROS 2 Humble)
```

## 2. Sim side (container `sim-platform`)
Serve the standard-G1 ROS scene (publishes /clock, /livox/lidar, /joint_states, camera;
kinematic base drive enabled). Use the wrapper — it sets the bridge `LD_LIBRARY_PATH`:
```bash
# one-shot
docker exec -d sim-platform bash -lc 'cd /workareas/simulation-platform && \
  bash scripts/run_sim_serve.sh --config configs/scenes/serve_g1_ros.yaml > docs/logs/_serve1.txt 2>&1'
# or the clean restart helper (kills any prior serve first):
bash scripts/sim_restart.sh configs/scenes/serve_g1_ros.yaml
```
Start the motion bridge (the agent's `:9876` robot-bridge stand-in → cmd_vel):
```bash
docker exec -d sim-platform bash -lc 'cd /workareas/simulation-platform && \
  PYTHONPATH=src /workspace/isaaclab/_isaac_sim/python.sh -m bridge.sim_motion_bridge \
  > docs/logs/_motion_bridge.log 2>&1'
```

## 3. Agent side (container `g1-agent`)
Build once (skips livox; the sim provides /livox/lidar):
```bash
docker exec g1-agent bash -lc 'export PATH=/usr/bin:/usr/local/bin:$PATH; source /opt/ros/humble/setup.bash; \
  cd /ros2_ws && colcon build --packages-select g1_agent_msgs --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 && \
  source install/setup.bash && colcon build --symlink-install --packages-skip g1_agent_msgs livox_ros_driver2 \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'
```
Launch the sim nav overlay (no hardware drivers, use_sim_time, sensor TFs):
```bash
docker exec -it g1-agent ./scripts/run_agent_sim.sh   # from the g1-agent repo; runs in g1-agent (kills prior + relaunches; add agent:=true for the LLM brain)
# equivalently, already inside g1-agent:  ros2 launch g1_agent_bringup g1_agent_sim.launch.py
```

## 4. Drive the robot
Directly (test):
```bash
docker exec sim-platform bash -lc 'cd /workareas/simulation-platform && \
  /workspace/isaaclab/_isaac_sim/python.sh test/sim_checks/send_cmd_vel.py --vx 0.25 --secs 4'
```
Via the agent's motion modes (no LLM needed):
```bash
docker exec g1-agent bash -lc 'source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; \
  python3 scripts/sim_activate_mode.py rotate_in_place "{\"degrees\": 90}"'
```
Full LLM agent (needs `GEMINI_API_KEY` in `~/g1-agent/.env`): launch with `agent:=true`.

## 5. View in foxglove
`foxglove_bridge` runs in the agent launch on `ws://localhost:8765`. In Foxglove Studio →
Open Connection → Foxglove WebSocket → that URL. Useful panels: 3D (TF + `/livox/lidar` +
`/rtabmap/odom`), Image (`/camera/camera/color/image_raw`), Map (`/map`).

## Cross-container topic check
```bash
bash test/sim_checks/ros_cross_check.sh /livox/lidar    # verifies a topic in BOTH containers
```

## Status / known limits
See `docs/logs/2026-06-01-ros2-sim-bridge-impl.md` for the full build log + root causes.
- Verified cross-container: `/clock`, `/livox/lidar`, `/joint_states`, camera RGB/depth/info;
  agent nav nodes run on the sim's graph; robot moves from the agent's `:9876` motion path.
- The agent container is **arm64 under QEMU** on this x86 host → rtabmap/icp run slowly.
- Locomotion is a **kinematic base drive** (faithful Holosoma/GR00T policy-walk needs the
  proper 29-DoF G1 USD + Unitree-order LowCmd_ remap — documented follow-up).
