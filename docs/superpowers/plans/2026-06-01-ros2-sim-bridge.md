# ROS 2 Sim Bridge (Sensors + Faithful Agent Integration) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the Isaac Sim standard-G1 publish the ROS 2 topics the `g1-agent` consumes (`/clock`, `/livox/lidar`, camera RGB-D, `/joint_states`) via a new flag-gated `simulation_platform/ros2/` module, so the agent runs against the sim as if on the real robot — with the control plane (lerobot/GR00T → ZMQ `LowCmd_`) unchanged except a dex3 lowstate fix.

**Architecture:** Two planes. **Control (existing):** lerobot + GR00T/Holosoma do velocity→`LowCmd_` agent-side and drive the sim over ZMQ `:6000`/`:6001` — no sim motion code; one fix adds `left/right_hand_state` to the `:6001` lowstate so lerobot's `connect()` doesn't time out. **Perception (new):** in-process Isaac OmniGraph ROS 2 publishers built in `simulation_platform/ros2/`, fired once per `sim.step()` via an `OnImpulseEvent` pulse (the "no `env.step`" paradigm), publish-only (no `rclpy` node). Faithful: raw sensors only; the agent's rtabmap owns odom/map.

**Tech Stack:** Python, Isaac Sim 4.5 + Isaac Lab v2.1.1 (`isaacsim.ros2.bridge` extension, `omni.graph.core`, `omni.replicator`), ROS 2 Humble (FastRTPS), pyzmq, `unitree_sdk2py`, pytest.

**Spec:** `docs/superpowers/specs/2026-06-01-ros2-sim-bridge-design.md`
**Research:** `docs/ros-bridge/references.md`

**Constraints (from CLAUDE.md):** All imports at canonical top level; Kit-dependent imports go in the post-boot section of `run_g1_sim` (existing pattern). No try/except or if-based fallback imports. Keep `robot/g1.py`'s ROS footprint to one `ros2.tick()` hook + the hand-state lines; all OmniGraph/ROS logic lives in `simulation_platform/ros2/`.

---

## Execution Protocol — real-sim monitoring

The OmniGraph/ROS code only runs inside the GPU sim container; the pure helpers
(Tasks 2–4) are plain pytest. Every Kit stage is gated on a real-sim check.

**Sim lifecycle (container `sim-platform`, host network):**
- Start the container once: `docker compose up -d sim`
- (Re)start serve after any sim-side edit:
  ```bash
  docker exec sim-platform bash -lc "pkill -f simulation_platform.cli; sleep 3"
  docker exec -d sim-platform bash -lc \
    'RMW_IMPLEMENTATION=rmw_fastrtps_cpp /workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
       serve --config configs/scenes/serve_g1_ros.yaml > /workareas/simulation-platform/.sim_serve.log 2>&1'
  ```
- Wait for boot (poll, ~180s budget): log contains `Entering main loop` and `[ros2] graph ready`.
- Monitor (filtered — never stream raw Kit output):
  `docker exec sim-platform bash -lc 'grep -nE "\[g1-sim\]|\[ros2\]|Traceback|Error|ROS2|main loop" /workareas/simulation-platform/.sim_serve.log | tail -40'`

**ROS 2 topic checks** (the agent container has ROS 2 Humble + FastRTPS on the same
host network and `ROS_DOMAIN_ID=0`):
```bash
docker compose up -d agent
docker exec g1-agent bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list && \
  timeout 5 ros2 topic hz /livox/lidar'
```
(If the agent container's arm64 image isn't available on this host, any ROS 2 Humble
shell on the host network with `ROS_DOMAIN_ID=0` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
works.)

**ZMQ lowstate checks** (no ROS needed) use a short pyzmq SUB on `:6001`, modeled on
`test/test_zmq_raw.py`.

**Delegation:** dispatch an implementation subagent per task (code + unit tests), and a
separate verification subagent to drive the real sim (restart serve, run the topic/zmq
checks, grep the filtered log) and report pass/fail — keeps verbose Kit logs out of the
main context. Review diffs between tasks.

---

## File Structure

| File | Create/Modify | Responsibility |
| --- | --- | --- |
| `docs/ros-bridge/isaac-ros2-api-notes.md` | Create (Task 1) | In-container-verified extension name, OmniGraph node-type strings, lidar config name, RMW/LD_LIBRARY_PATH — the authority the code references |
| `src/simulation_platform/ros2/__init__.py` | Create | Package marker (empty; keeps `config` importable without Kit) |
| `src/simulation_platform/ros2/config.py` | Create | `Ros2Config` dataclass + `from_extras()` (Kit-free, unit-tested) |
| `src/simulation_platform/ros2/graph.py` | Create | `NODE_TYPES` + `build_clock_joint_graph_spec()` → pure data for the clock/joint_states ActionGraph (Kit-free, unit-tested) |
| `src/simulation_platform/ros2/sensors.py` | Create | Create RTX LiDAR (+camera) prims + attach ROS 2 writers; return handles (Kit) |
| `src/simulation_platform/ros2/bridge.py` | Create | `Ros2SensorBridge`: enable ext → sensors → graph → `tick()` → `shutdown()` (Kit) |
| `src/simulation_platform/bridge/dds_zmq_bridge.py` | Modify | Add `build_hand_state()` helper (unit-tested) |
| `src/simulation_platform/robot/g1.py` | Modify | Post-boot: build `Ros2SensorBridge` when enabled; `ros2.tick()` hook; add `left/right_hand_state` to the `:6001` lowstate; shutdown |
| `configs/scenes/serve_g1_ros.yaml` | Create | Standard-G1 serve scene with `extras.ros2.enable` |
| `tests/ros2/test_config.py` | Create | Unit tests for `Ros2Config.from_extras` |
| `tests/ros2/test_graph.py` | Create | Unit tests for the graph-spec builder |
| `tests/bridge/test_hand_state.py` | Create | Unit tests for `build_hand_state` |

Run unit tests with `PYTHONPATH=src python3 -m pytest <path> -v` (no Kit/GPU needed — run
on the host or inside `sim-platform`).

---

## Stage 0 — De-risk the vendor API (do this first)

### Task 1: Verify the Isaac 4.5 ROS 2 bridge API in-container

The spec's #1 risk: node-type strings + the lidar/camera publish mechanism are from
Isaac **5.1** docs; we run **4.5**. Resolve it before writing graph/sensor code.

**Files:** Create `docs/ros-bridge/isaac-ros2-api-notes.md`

- [ ] **Step 1: Enable the bridge + dump node types and the lidar config dir**

In the sim container, run:
```bash
docker exec sim-platform bash -lc '/workspace/isaaclab/isaaclab.sh -p -c "
from isaacsim.core.utils.extensions import enable_extension
ok = enable_extension(\"isaacsim.ros2.bridge\"); print(\"ENABLE\", ok)
import omni.graph.core as og
names = [n for n in og.get_node_type_names() if \"ros2\" in n.lower() or \"isaac\" in n.lower()]
for n in sorted(names):
    if any(k in n for k in [\"PublishClock\",\"PublishJointState\",\"RtxLidar\",\"CameraHelper\",\"ReadSimulationTime\",\"OnImpulseEvent\",\"SimulationGate\",\"PublishTransformTree\",\"ROS2Context\",\"CreateRenderProduct\"]):
        print(\"NODE\", n)
import os, glob
root = os.environ.get(\"ISAAC_SIM_PATH\", \"/workspace/isaaclab/_isaac_sim\")
print(\"LIDAR_CFG\", glob.glob(root+\"/**/Lidar/**/*.json\", recursive=True)[:20])
"'
```
Record the exact ENABLE result, the matched NODE type strings, and available LiDAR
config JSON names (look for a Unitree/Livox/`L1`/`mid360`-like profile, else a generic
rotating/solid-state profile).

- [ ] **Step 2: Confirm RMW + bridge lib path**

```bash
docker exec sim-platform bash -lc 'echo RMW=$RMW_IMPLEMENTATION; \
  ls /workspace/isaaclab/_isaac_sim/exts/isaacsim.ros2.bridge/humble/lib 2>/dev/null | head'
```
Confirm the bridge has a `humble/lib` dir (FastRTPS). Note whether `RMW_IMPLEMENTATION`
must be forced to `rmw_fastrtps_cpp` for the bridge to match the agent (it must — the
compose default is `rmw_cyclonedds_cpp` for the Unitree SDK, which does NOT use rmw; the
serve command in the Execution Protocol overrides it to fastrtps for the ROS 2 side).

- [ ] **Step 3: Write the notes file**

Create `docs/ros-bridge/isaac-ros2-api-notes.md` capturing, as the authority for later
tasks: the verified extension name, each node-type string (clock, joint-state,
read-sim-time, on-impulse, simulation-gate, rtx-lidar-helper, camera-helper,
create-render-product, publish-transform-tree, ros2-context), the chosen LiDAR config
name, the camera publish mechanism (OmniGraph `ROS2CameraHelper` vs `rep.writers.get`),
and the RMW/LD_LIBRARY_PATH facts. If a name differs from the spec's §4.4, this file wins
and `graph.py`/`sensors.py` use these values.

- [ ] **Step 4: Commit**

```bash
git add docs/ros-bridge/isaac-ros2-api-notes.md
git commit -m "docs(ros2): verified Isaac 4.5 ROS2 bridge node types + lidar config"
```

---

## Stage 1 — Pure helpers (TDD, no Kit)

### Task 2: `Ros2Config` parser

**Files:** Create `src/simulation_platform/ros2/__init__.py` (empty),
`src/simulation_platform/ros2/config.py`; Test `tests/ros2/test_config.py`

- [ ] **Step 1: Write the failing test**

Create `tests/ros2/test_config.py`:
```python
from simulation_platform.ros2.config import Ros2Config


def test_disabled_by_default_from_none():
    cfg = Ros2Config.from_extras(None)
    assert cfg.enable is False
    assert cfg.lidar.topic == "/livox/lidar"
    assert cfg.lidar.frame_id == "mid360_link"
    assert cfg.camera.enable is False


def test_partial_overrides_keep_defaults():
    cfg = Ros2Config.from_extras(
        {"ros2": {"enable": True, "domain_id": 0,
                  "lidar": {"rate_hz": 20.0},
                  "camera": {"enable": True}}}
    )
    assert cfg.enable is True
    assert cfg.lidar.rate_hz == 20.0          # overridden
    assert cfg.lidar.topic == "/livox/lidar"  # default preserved
    assert cfg.camera.enable is True
    assert cfg.joint_states_topic == "/joint_states"


def test_ignores_missing_ros2_key():
    cfg = Ros2Config.from_extras({"something_else": 1})
    assert cfg.enable is False
```

- [ ] **Step 2: Run test to verify it fails**

Run: `PYTHONPATH=src python3 -m pytest tests/ros2/test_config.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'simulation_platform.ros2'`

- [ ] **Step 3: Write the implementation**

Create `src/simulation_platform/ros2/__init__.py` (empty file).
Create `src/simulation_platform/ros2/config.py`:
```python
"""Typed view over the `extras.ros2` config block. Kit-free (no omni imports) so it
imports cheaply and is unit-testable without the simulator."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class LidarCfg:
    parent: str = "/World/Robot"
    topic: str = "/livox/lidar"
    frame_id: str = "mid360_link"
    rate_hz: float = 10.0
    translation: tuple[float, float, float] = (0.0002835, 0.00003, 0.08618)
    rotation_pitch: float = 0.0401
    config: str = "Unitree_L1"  # overwritten from Task 1 notes if the 4.5 name differs


@dataclass
class CameraCfg:
    enable: bool = False
    topic_ns: str = "/camera/camera"
    frame_id: str = "camera_color_optical_frame"
    width: int = 640
    height: int = 480
    rate_hz: float = 30.0
    translation: tuple[float, float, float] = (0.0576, 0.0175, 0.0999)
    rotation_pitch: float = 0.8308


@dataclass
class Ros2Config:
    enable: bool = False
    domain_id: int = 0
    clock_topic: str = "/clock"
    joint_states_topic: str = "/joint_states"
    joint_states_rate_hz: float = 50.0
    lidar: LidarCfg = field(default_factory=LidarCfg)
    camera: CameraCfg = field(default_factory=CameraCfg)

    @classmethod
    def from_extras(cls, extras: dict | None) -> "Ros2Config":
        block = (extras or {}).get("ros2", {}) or {}
        lidar = LidarCfg(**{**LidarCfg().__dict__, **(block.get("lidar") or {})})
        camera = CameraCfg(**{**CameraCfg().__dict__, **(block.get("camera") or {})})
        top = {k: v for k, v in block.items() if k in {
            "enable", "domain_id", "clock_topic", "joint_states_topic",
            "joint_states_rate_hz"}}
        return cls(lidar=lidar, camera=camera, **top)
```

- [ ] **Step 4: Run test to verify it passes**

Run: `PYTHONPATH=src python3 -m pytest tests/ros2/test_config.py -v`
Expected: PASS (3 passed)

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/ros2/__init__.py src/simulation_platform/ros2/config.py tests/ros2/test_config.py
git commit -m "feat(ros2): Ros2Config parser over extras.ros2"
```

---

### Task 3: Clock + joint-state ActionGraph spec builder

Pure data describing the OmniGraph ActionGraph for `/clock` + `/joint_states`. Sensors
(lidar/camera) are handled separately in `sensors.py` (they need runtime render-product
paths), so they are NOT in this spec.

**Files:** Create `src/simulation_platform/ros2/graph.py`; Test `tests/ros2/test_graph.py`

- [ ] **Step 1: Write the failing test**

Create `tests/ros2/test_graph.py`:
```python
from simulation_platform.ros2.config import Ros2Config
from simulation_platform.ros2.graph import build_clock_joint_graph_spec, NODE_TYPES


def test_spec_has_clock_and_jointstate_nodes_with_topics():
    cfg = Ros2Config.from_extras({"ros2": {"enable": True}})
    spec = build_clock_joint_graph_spec(cfg, articulation_prim="/World/Robot")
    types = {t for _, t in spec["create_nodes"]}
    assert NODE_TYPES["clock"] in types
    assert NODE_TYPES["joint_state"] in types
    assert NODE_TYPES["on_impulse"] in types
    values = dict((k, v) for k, v in spec["set_values"])
    assert values["PublishClock.inputs:topicName"] == "/clock"
    assert values["PublishJointState.inputs:topicName"] == "/joint_states"
    assert values["Context.inputs:domain_id"] == 0


def test_impulse_drives_every_publisher():
    cfg = Ros2Config.from_extras({"ros2": {"enable": True}})
    spec = build_clock_joint_graph_spec(cfg, articulation_prim="/World/Robot")
    src = {a for a, _ in spec["connect"]}
    assert "OnImpulse.outputs:execOut" in src  # trigger wired to publishers
```

- [ ] **Step 2: Run test to verify it fails**

Run: `PYTHONPATH=src python3 -m pytest tests/ros2/test_graph.py -v`
Expected: FAIL — `ModuleNotFoundError: ... ros2.graph`

- [ ] **Step 3: Write the implementation**

Create `src/simulation_platform/ros2/graph.py`:
```python
"""Pure-data description of the clock+joint_state ROS2 ActionGraph.

Returns plain tuples/lists so it is unit-testable without Kit; `bridge.py` maps the
result onto `og.Controller.Keys.{CREATE_NODES,CONNECT,SET_VALUES}`. Node-type strings
are centralized in NODE_TYPES — if Task 1's in-container check finds different names for
Isaac 4.5, change them HERE only.
"""

from __future__ import annotations

from simulation_platform.ros2.config import Ros2Config

NODE_TYPES = {
    "on_impulse": "omni.graph.action.OnImpulseEvent",
    "context": "isaacsim.ros2.bridge.ROS2Context",
    "read_time": "isaacsim.core.nodes.IsaacReadSimulationTime",
    "clock": "isaacsim.ros2.bridge.ROS2PublishClock",
    "joint_state": "isaacsim.ros2.bridge.ROS2PublishJointState",
    "gate": "isaacsim.core.nodes.IsaacSimulationGate",
    "rtx_lidar": "isaacsim.ros2.bridge.ROS2RtxLidarHelper",
    "camera_helper": "isaacsim.ros2.bridge.ROS2CameraHelper",
    "create_render_product": "isaacsim.core.nodes.IsaacCreateRenderProduct",
    "publish_tf": "isaacsim.ros2.bridge.ROS2PublishTransformTree",
}


def build_clock_joint_graph_spec(cfg: Ros2Config, articulation_prim: str) -> dict:
    """Nodes/connections/values for /clock + /joint_states, fired by OnImpulseEvent."""
    create_nodes = [
        ("OnImpulse", NODE_TYPES["on_impulse"]),
        ("Context", NODE_TYPES["context"]),
        ("ReadTime", NODE_TYPES["read_time"]),
        ("PublishClock", NODE_TYPES["clock"]),
        ("PublishJointState", NODE_TYPES["joint_state"]),
    ]
    connect = [
        ("OnImpulse.outputs:execOut", "PublishClock.inputs:execIn"),
        ("OnImpulse.outputs:execOut", "PublishJointState.inputs:execIn"),
        ("Context.outputs:context", "PublishClock.inputs:context"),
        ("Context.outputs:context", "PublishJointState.inputs:context"),
        ("ReadTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        ("ReadTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
    ]
    set_values = [
        ("Context.inputs:domain_id", cfg.domain_id),
        ("Context.inputs:useDomainIDEnvVar", False),
        ("PublishClock.inputs:topicName", cfg.clock_topic),
        ("PublishJointState.inputs:topicName", cfg.joint_states_topic),
        ("PublishJointState.inputs:targetPrim", articulation_prim),
    ]
    return {"create_nodes": create_nodes, "connect": connect, "set_values": set_values}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `PYTHONPATH=src python3 -m pytest tests/ros2/test_graph.py -v`
Expected: PASS (2 passed)

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/ros2/graph.py tests/ros2/test_graph.py
git commit -m "feat(ros2): clock+joint_state ActionGraph spec builder"
```

---

### Task 4: `build_hand_state` helper (the dex3 lowstate fix)

**Files:** Modify `src/simulation_platform/bridge/dds_zmq_bridge.py`; Test `tests/bridge/test_hand_state.py`

- [ ] **Step 1: Write the failing test**

Create `tests/bridge/test_hand_state.py`:
```python
from simulation_platform.bridge.dds_zmq_bridge import build_hand_state


def test_zero_filled_when_no_indices():
    hs = build_hand_state(None, None, None, None)
    assert len(hs) == 7
    assert hs[0] == {"q": 0.0, "dq": 0.0, "tau_est": 0.0}


def test_maps_from_joint_arrays_when_indices_given():
    pos = [0.1 * i for i in range(40)]
    vel = [0.0] * 40
    tau = [1.0 * i for i in range(40)]
    hs = build_hand_state(pos, vel, tau, [29, 30, 31, 32, 33, 34, 35])
    assert len(hs) == 7
    assert hs[0]["q"] == pos[29]
    assert hs[6]["tau_est"] == tau[35]
```

- [ ] **Step 2: Run test to verify it fails**

Run: `PYTHONPATH=src python3 -m pytest tests/bridge/test_hand_state.py -v`
Expected: FAIL — `ImportError: cannot import name 'build_hand_state'`

- [ ] **Step 3: Write the implementation**

In `src/simulation_platform/bridge/dds_zmq_bridge.py`, after `handstate_to_list` (around
line 94), add:
```python
def build_hand_state(joint_pos, joint_vel, joint_torque, isaac_indices) -> list[dict[str, float]]:
    """Dex3 hand-state list (7 motors) for the :6001 lowstate JSON.

    lerobot connects with dex3=True and times out after 10s if left/right_hand_state are
    absent (unitree_g1.py connect()). Standard g1.usd has no finger joints, so pass
    isaac_indices=None to emit 7 zero motors (presence alone satisfies connect()). A
    future g1-with-dex3 USD passes the 7 Isaac finger-joint indices to report real state.
    """
    if not isaac_indices:
        return [{"q": 0.0, "dq": 0.0, "tau_est": 0.0} for _ in range(7)]
    out = []
    for ii in isaac_indices:
        out.append({
            "q": float(joint_pos[ii]),
            "dq": float(joint_vel[ii]) if joint_vel and ii < len(joint_vel) else 0.0,
            "tau_est": float(joint_torque[ii]) if joint_torque and ii < len(joint_torque) else 0.0,
        })
    return out
```

- [ ] **Step 4: Run test to verify it passes**

Run: `PYTHONPATH=src python3 -m pytest tests/bridge/test_hand_state.py -v`
Expected: PASS (2 passed)

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/bridge/dds_zmq_bridge.py tests/bridge/test_hand_state.py
git commit -m "feat(bridge): build_hand_state helper for dex3 lowstate (unblocks lerobot connect)"
```

---

## Stage 2 — v1a: LiDAR + clock + joint_states in the sim (real-sim gated)

### Task 5: `sensors.py` — RTX LiDAR prim + ROS 2 publisher

**Files:** Create `src/simulation_platform/ros2/sensors.py`

> Kit code — verified in Task 8, not pytest. Use the LiDAR config name + publish
> mechanism confirmed in `docs/ros-bridge/isaac-ros2-api-notes.md` (Task 1). The code
> below is the OmniGraph-helper path; if Task 1 found the writer-API path
> (`rep.writers.get("RtxLidar"+"ROS2PublishPointCloud")`), implement that instead and
> keep the same function signature.

- [ ] **Step 1: Implement `create_lidar`**

Create `src/simulation_platform/ros2/sensors.py`:
```python
"""Create RTX LiDAR (and later camera) sensor prims on the robot and wire their ROS 2
publishers. Kit-dependent — import only after the bridge extension is enabled."""

from __future__ import annotations

import omni.replicator.core as rep
from isaacsim.sensors.rtx import LidarRtx

from simulation_platform.ros2.config import LidarCfg
from simulation_platform.ros2.graph import NODE_TYPES


def create_lidar(cfg: LidarCfg, domain_id: int) -> str:
    """Spawn an RTX LiDAR under cfg.parent and attach a PointCloud2 ROS2 publisher.

    Returns the render-product path. The publisher fires on render at cfg.rate_hz
    (throttled by the helper's IsaacSimulationGate)."""
    lidar = LidarRtx(
        prim_path=f"{cfg.parent}/mid360",
        config_file_name=cfg.config,
        translation=cfg.translation,
        orientation=_pitch_quat(cfg.rotation_pitch),
    )
    render_product = rep.create.render_product(lidar.prim_path, [1, 1], name="mid360_rp")
    import omni.graph.core as og
    og.Controller.edit(
        {"graph_path": "/ROS2_Lidar", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", NODE_TYPES["on_impulse"]),
                ("Context", NODE_TYPES["context"]),
                ("LidarHelper", NODE_TYPES["rtx_lidar"]),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:execOut", "LidarHelper.inputs:execIn"),
                ("Context.outputs:context", "LidarHelper.inputs:context"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("Context.inputs:domain_id", domain_id),
                ("LidarHelper.inputs:topicName", cfg.topic),
                ("LidarHelper.inputs:frameId", cfg.frame_id),
                ("LidarHelper.inputs:type", "point_cloud"),
                ("LidarHelper.inputs:renderProductPath", render_product.path),
            ],
        },
    )
    return render_product.path


def _pitch_quat(pitch: float) -> tuple[float, float, float, float]:
    import math
    h = pitch / 2.0
    return (math.cos(h), 0.0, math.sin(h), 0.0)  # (w, x, y, z) about Y
```

- [ ] **Step 2: Smoke-compile**

Run: `python3 -m py_compile src/simulation_platform/ros2/sensors.py && echo OK`
Expected: `OK` (full import requires Kit; verified in Task 8).

- [ ] **Step 3: Commit**

```bash
git add src/simulation_platform/ros2/sensors.py
git commit -m "feat(ros2): RTX LiDAR prim + PointCloud2 ROS2 publisher"
```

---

### Task 6: `bridge.py` — `Ros2SensorBridge` orchestrator

**Files:** Create `src/simulation_platform/ros2/bridge.py`

- [ ] **Step 1: Implement the orchestrator**

Create `src/simulation_platform/ros2/bridge.py`:
```python
"""Ros2SensorBridge: builds the in-process ROS2 publishers and exposes one tick() the
sim loop calls. Publish-only — no rclpy node/spin. Construct AFTER the bridge extension
is enabled (g1.py does this post-boot)."""

from __future__ import annotations

import omni.graph.core as og

from simulation_platform.ros2.config import Ros2Config
from simulation_platform.ros2.graph import build_clock_joint_graph_spec
from simulation_platform.ros2.sensors import create_lidar

_GRAPH = "/ROS2_ClockJoint"
_IMPULSE = f"{_GRAPH}/OnImpulse"
_LIDAR_IMPULSE = "/ROS2_Lidar/OnTick"


class Ros2SensorBridge:
    def __init__(self, cfg: Ros2Config, articulation_prim: str):
        self._cfg = cfg
        spec = build_clock_joint_graph_spec(cfg, articulation_prim)
        og.Controller.edit(
            {"graph_path": _GRAPH, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: spec["create_nodes"],
                og.Controller.Keys.CONNECT: spec["connect"],
                og.Controller.Keys.SET_VALUES: spec["set_values"],
            },
        )
        self._impulses = [_IMPULSE]
        if cfg.lidar:
            create_lidar(cfg.lidar, cfg.domain_id)
            self._impulses.append(_LIDAR_IMPULSE)
        print("[ros2] graph ready")

    def tick(self) -> None:
        """Fire every publisher's OnImpulseEvent once (call each sim.step())."""
        for path in self._impulses:
            og.Controller.set(
                og.Controller.attribute(f"{path}.state:enableImpulse"), True)

    def shutdown(self) -> None:
        print("[ros2] shutdown")
```

- [ ] **Step 2: Smoke-compile**

Run: `python3 -m py_compile src/simulation_platform/ros2/bridge.py && echo OK`
Expected: `OK`

- [ ] **Step 3: Commit**

```bash
git add src/simulation_platform/ros2/bridge.py
git commit -m "feat(ros2): Ros2SensorBridge orchestrator + tick() loop hook"
```

---

### Task 7: Wire into `g1.py` + config + hand-state

**Files:** Modify `src/simulation_platform/robot/g1.py`; Create `configs/scenes/serve_g1_ros.yaml`

- [ ] **Step 1: Create the serve config**

Create `configs/scenes/serve_g1_ros.yaml`:
```yaml
name: g1-ros-serve
asset_path: "${NUCLEUS}/Environments/Simple_Warehouse/warehouse.usd"
physics_dt: 0.008333
rendering_dt: 0.033333
headless: true
livestream: 2
device: "cuda:0"
robot:
  usd_path: "${NUCLEUS}/IsaacLab/Robots/Unitree/G1/g1.usd"
  cfg_path: g1
  prim_path: /World/Robot
  translation: [0.0, 0.0, 0.85]
extras:
  ros2:
    enable: true
    domain_id: 0
    lidar: { rate_hz: 10.0 }
    camera: { enable: false }     # v1b flips this on
```

- [ ] **Step 2: Enable the extension + import the bridge (post-boot section)**

In `g1.py`, inside `run_g1_sim`, in the Kit-dependent import block (after the existing
`import isaaclab.sim as sim_utils` etc., ~line 92), add:
```python
    from isaacsim.core.utils.extensions import enable_extension
    from simulation_platform.ros2.config import Ros2Config

    ros2_cfg = Ros2Config.from_extras(getattr(cfg, "extras", None))
    ros2 = None
    if ros2_cfg.enable:
        enable_extension("isaacsim.ros2.bridge")
        from simulation_platform.ros2.bridge import Ros2SensorBridge  # post-enable import
```

- [ ] **Step 3: Construct the bridge after `sim.reset()` / `robot.reset()`**

In `g1.py`, right after the existing `robot.reset()` (~line 142, where the robot is
spawned and the timeline is playing), add:
```python
    if ros2_cfg.enable:
        ros2 = Ros2SensorBridge(ros2_cfg, robot_cfg.prim_path)
```

- [ ] **Step 4: Add the loop hook**

In `g1.py`, immediately after the existing `robot.update(dt)` (line 320), add:
```python
            if ros2 is not None:
                ros2.tick()
```

- [ ] **Step 5: Add hand-state to the published lowstate**

In `g1.py`, update the import from the bridge to include the helper. Change:
```python
from simulation_platform.bridge.dds_zmq_bridge import dict_to_lowcmd, lowstate_to_dict
```
to:
```python
from simulation_platform.bridge.dds_zmq_bridge import build_hand_state, dict_to_lowcmd, lowstate_to_dict
```
Then, right after the existing `state_dict = lowstate_to_dict(low_state)` (line 351), add:
```python
            # dex3 hand state — present so lerobot's dex3=True connect() doesn't time out.
            # g1.usd has no finger joints → zero-filled; a g1-with-dex3 USD would pass indices.
            state_dict["left_hand_state"] = build_hand_state(joint_pos, joint_vel, joint_torque, None)
            state_dict["right_hand_state"] = build_hand_state(joint_pos, joint_vel, joint_torque, None)
```

- [ ] **Step 6: Shutdown the bridge**

In `g1.py`'s `finally:` block (~line 370), before `sim.stop()`, add:
```python
        if ros2 is not None:
            ros2.shutdown()
```

- [ ] **Step 7: Smoke-compile**

Run: `python3 -m py_compile src/simulation_platform/robot/g1.py && echo OK`
Expected: `OK`

- [ ] **Step 8: Commit**

```bash
git add src/simulation_platform/robot/g1.py configs/scenes/serve_g1_ros.yaml
git commit -m "feat(ros2): wire Ros2SensorBridge + hand-state into g1.py serve loop"
```

---

### Task 8: Real-sim gate — v1a topics + lowstate hand-state

**Files:** none (verification)

- [ ] **Step 1: (Re)start serve with `serve_g1_ros.yaml`** (Execution Protocol). Wait for
  `Entering main loop` + `[ros2] graph ready`; grep the log for `Traceback`/`Error`.

- [ ] **Step 2: Verify ROS 2 topics** (agent container or any ROS 2 Humble shell on the
  host net, `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`):
  ```bash
  docker exec g1-agent bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list'
  ```
  Expected: `/clock`, `/livox/lidar`, `/joint_states` present.
  ```bash
  docker exec g1-agent bash -lc 'source /opt/ros/humble/setup.bash && timeout 6 ros2 topic hz /livox/lidar'
  ```
  Expected: ~10 Hz. `ros2 topic echo --once /livox/lidar` shows non-empty `data`.
  `ros2 topic echo --once /clock` advances between calls.

- [ ] **Step 3: Verify lowstate hand-state** (ZMQ SUB on `:6001`, no ROS):
  ```bash
  docker exec sim-platform bash -lc '/workspace/isaaclab/isaaclab.sh -p -c "
import zmq, json
s = zmq.Context().socket(zmq.SUB); s.setsockopt(zmq.SUBSCRIBE, b\"\"); s.setsockopt(zmq.CONFLATE,1)
s.connect(\"tcp://127.0.0.1:6001\")
d = json.loads(s.recv())[\"data\"]
print(\"left\", len(d[\"left_hand_state\"]), \"right\", len(d[\"right_hand_state\"]), \"motors\", len(d[\"motor_state\"]))
"'
  ```
  Expected: `left 7 right 7 motors 35`.

- [ ] **Step 4: Gate.** All three pass → v1a done. If topics are absent, check the
  RMW match (serve must run with `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`) and
  `ROS_DOMAIN_ID=0` on both sides, and that the timeline is playing (`sim.reset()` ran).
  Record results; do not advance until green.

---

## Stage 3 — v1b: Camera (RGB + aligned depth + camera_info + optical TF)

### Task 9: Camera in `sensors.py` + optical-frame TF

**Files:** Modify `src/simulation_platform/ros2/sensors.py`, `src/simulation_platform/ros2/bridge.py`, `configs/scenes/serve_g1_ros.yaml`

> Kit code — verified in Task 10. Use the camera publish mechanism confirmed in Task 1
> (OmniGraph `ROS2CameraHelper` for rgb + depth + a `camera_info` helper, plus a
> `ROS2PublishTransformTree` for `d435_link → camera_color_optical_frame`).

- [ ] **Step 1: Add `create_camera` to `sensors.py`**

Append to `src/simulation_platform/ros2/sensors.py`:
```python
from simulation_platform.ros2.config import CameraCfg


def create_camera(cfg: CameraCfg, domain_id: int, mount_prim: str) -> None:
    """Spawn an RGB-D camera and publish color/aligned-depth/camera_info on ROS2, plus
    the d435_link -> camera_color_optical_frame static TF (the realsense driver normally
    emits this; the sim replaces that driver)."""
    from isaacsim.sensors.camera import Camera
    cam = Camera(
        prim_path=f"{mount_prim}/d435",
        resolution=(cfg.width, cfg.height),
        translation=cfg.translation,
        orientation=_pitch_quat(cfg.rotation_pitch),
    )
    cam.initialize()
    rp = rep.create.render_product(cam.prim_path, (cfg.width, cfg.height), name="d435_rp")
    import omni.graph.core as og
    og.Controller.edit(
        {"graph_path": "/ROS2_Camera", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", NODE_TYPES["on_impulse"]),
                ("Context", NODE_TYPES["context"]),
                ("Rgb", NODE_TYPES["camera_helper"]),
                ("Depth", NODE_TYPES["camera_helper"]),
                ("Info", NODE_TYPES["camera_helper"]),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:execOut", "Rgb.inputs:execIn"),
                ("OnTick.outputs:execOut", "Depth.inputs:execIn"),
                ("OnTick.outputs:execOut", "Info.inputs:execIn"),
                ("Context.outputs:context", "Rgb.inputs:context"),
                ("Context.outputs:context", "Depth.inputs:context"),
                ("Context.outputs:context", "Info.inputs:context"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("Context.inputs:domain_id", domain_id),
                ("Rgb.inputs:renderProductPath", rp.path),
                ("Rgb.inputs:type", "rgb"),
                ("Rgb.inputs:topicName", f"{cfg.topic_ns}/color/image_raw"),
                ("Rgb.inputs:frameId", cfg.frame_id),
                ("Depth.inputs:renderProductPath", rp.path),
                ("Depth.inputs:type", "depth"),
                ("Depth.inputs:topicName", f"{cfg.topic_ns}/aligned_depth_to_color/image_raw"),
                ("Depth.inputs:frameId", cfg.frame_id),
                ("Info.inputs:renderProductPath", rp.path),
                ("Info.inputs:type", "camera_info"),
                ("Info.inputs:topicName", f"{cfg.topic_ns}/color/camera_info"),
                ("Info.inputs:frameId", cfg.frame_id),
            ],
        },
    )
    _publish_optical_tf(cfg, domain_id, mount_prim)


def _publish_optical_tf(cfg: CameraCfg, domain_id: int, mount_prim: str) -> None:
    """Static TF d435_link -> camera_color_optical_frame (optical = z-forward)."""
    import omni.graph.core as og
    og.Controller.edit(
        {"graph_path": "/ROS2_CameraTF", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", NODE_TYPES["on_impulse"]),
                ("Context", NODE_TYPES["context"]),
                ("Tf", NODE_TYPES["publish_tf"]),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:execOut", "Tf.inputs:execIn"),
                ("Context.outputs:context", "Tf.inputs:context"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("Context.inputs:domain_id", domain_id),
                ("Tf.inputs:parentPrim", f"{mount_prim}/d435"),
                ("Tf.inputs:targetPrims", [f"{mount_prim}/d435"]),
            ],
        },
    )
```

- [ ] **Step 2: Construct the camera in `bridge.py`**

In `Ros2SensorBridge.__init__`, after the lidar block, add:
```python
        if cfg.camera.enable:
            from simulation_platform.ros2.sensors import create_camera
            create_camera(cfg.camera, cfg.domain_id, cfg.lidar.parent)
            self._impulses += ["/ROS2_Camera/OnTick", "/ROS2_CameraTF/OnTick"]
```

- [ ] **Step 3: Flip camera on in the config**

In `configs/scenes/serve_g1_ros.yaml`, change `camera: { enable: false }` to:
```yaml
    camera: { enable: true, rate_hz: 30.0 }
```

- [ ] **Step 4: Smoke-compile**

Run: `python3 -m py_compile src/simulation_platform/ros2/sensors.py src/simulation_platform/ros2/bridge.py && echo OK`
Expected: `OK`

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/ros2/sensors.py src/simulation_platform/ros2/bridge.py configs/scenes/serve_g1_ros.yaml
git commit -m "feat(ros2): RGB-D camera publishers + camera optical-frame TF"
```

---

### Task 10: Real-sim gate — v1b camera + full SLAM

**Files:** none (verification)

- [ ] **Step 1: Restart serve** with the camera enabled (Execution Protocol). Grep log
  for errors.

- [ ] **Step 2: Verify camera topics** (agent container):
  ```bash
  docker exec g1-agent bash -lc 'source /opt/ros/humble/setup.bash && ros2 topic list | grep camera'
  ```
  Expected: `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`,
  `/camera/camera/color/camera_info`. Check `ros2 topic hz` on color ≈ camera rate.
  ```bash
  docker exec g1-agent bash -lc 'source /opt/ros/humble/setup.bash && \
    timeout 5 ros2 run tf2_ros tf2_echo d435_link camera_color_optical_frame'
  ```
  Expected: a transform resolves.

- [ ] **Step 3: Full SLAM closes** — launch the agent stack against the sim:
  ```bash
  docker exec g1-agent bash -lc 'cd /ros2_ws && source install/setup.bash 2>/dev/null; \
    source /opt/ros/humble/setup.bash; \
    ros2 launch g1_agent_bringup g1_agent.launch.py &
    sleep 30; ros2 topic list | grep -E "rtabmap/odom|/map"; \
    timeout 5 ros2 run tf2_ros tf2_echo map pelvis'
  ```
  Expected: `/rtabmap/odom` and `/map` appear; `map→pelvis` resolves.
  (Requires the agent's sim-bringup overlay disabling the real livox/realsense drivers +
  the zero `joint_state_publisher`, and `GEMINI_API_KEY` for the brain — see §7 of the
  spec. If the overlay isn't ready, stop after confirming rtabmap consumes the sim's
  `/livox/lidar` + camera and produces odom.)

- [ ] **Step 4: Gate.** Camera topics + TF + rtabmap odom/map present → v1b done. Record
  results.

---

## Self-Review

**Spec coverage:**
- Plane B `ros2/` module (clock/lidar/joint_states/camera/TF) → Tasks 2,3,5,6,7,9.
- Manual-loop hook (OnImpulseEvent pulse, no spin_once) → Tasks 6,7.
- `/clock` + sim-time stamps + `use_sim_time` (agent side already wired) → Tasks 3,7.
- Faithful (raw sensors only; rtabmap owns odom/map) → no odom/map task (intentional);
  verified in Task 10.
- Camera optical-frame TF (sim replaces realsense) → Task 9.
- dex3 lowstate fix → Task 4 + Task 7 Step 5; verified Task 8 Step 3.
- Config (`extras.ros2`) → Tasks 2,7.
- Version-caveat de-risk (4.5 node strings/RMW/lidar config) → Task 1 (front-loaded).
- Staged v1a → v1b → Stages 2 and 3 with real-sim gates (Tasks 8, 10).

**Placeholder scan:** node-type strings + lidar config name are centralized in
`NODE_TYPES`/`LidarCfg.config` and explicitly resolved by Task 1 (not left vague). The
`<mount_link>` in the spec's config example is concretized here to `/World/Robot` +
`/mid360`/`/d435` child prims. No TBD/TODO steps.

**Type consistency:** `Ros2Config`/`LidarCfg`/`CameraCfg` fields used in Tasks 5/6/9 match
Task 2. `build_clock_joint_graph_spec(cfg, articulation_prim)` signature consistent
Tasks 3/6. `build_hand_state(pos, vel, tau, indices)` consistent Tasks 4/7. `NODE_TYPES`
keys consistent across graph/sensors. `Ros2SensorBridge(cfg, prim).tick()/.shutdown()`
consistent Tasks 6/7.

**Known verification dependencies (not placeholders — real vendor-API risk):** the exact
OmniGraph node-type strings, the LiDAR config name, and whether camera/lidar publish via
OmniGraph helpers vs the `rep.writers.get` writer API are confirmed in Task 1 and slot
into `NODE_TYPES`/`sensors.py`; the RMW-match (`rmw_fastrtps_cpp`) is enforced in the
serve command and checked in Task 8.

---

## Execution Handoff

Plan complete and saved to `docs/superpowers/plans/2026-06-01-ros2-sim-bridge.md`. Two
execution options:

1. **Subagent-Driven (recommended)** — dispatch a fresh subagent per task, review between
   tasks, fast iteration (REQUIRED SUB-SKILL: superpowers:subagent-driven-development).
2. **Inline Execution** — execute tasks in this session with checkpoints (REQUIRED
   SUB-SKILL: superpowers:executing-plans).

Which approach?
