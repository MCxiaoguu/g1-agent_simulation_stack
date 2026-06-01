# G1-D Sim Bridge (Two-Port Mobile-Manipulation Interface) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Give the Isaac Sim G1-D the same two-interface control surface as the real robot — arms over the existing lerobot ZMQ `rt/lowcmd` path (untouched), and the wheeled base + lift over a new dedicated `AgvClient` RPC port with status-return — plus an interactive notebook to drive and verify it.

**Architecture:** One bridge, two ports. Arms stay on ZMQ 6000/6001 (lerobot payload, unchanged). The base moves to a dedicated ZMQ 6002 RPC (`DEALER`↔`ROUTER`): the agent holds a thin `AgvClient` wrapper with the real SDK's `Move`/`HeightAdjust` API; the sim (`g1.py`) applies commands to Isaac wheels/lift and replies a status code; on hardware the same wrapper hits `run_g1_server`, which holds the genuine DDS `AgvClient`. Lift height/velocity is streamed back inside the existing 6001 `rt/lowstate` JSON as a `hispeed_state` field.

**Tech Stack:** Python, pyzmq (DEALER/ROUTER + PUSH/PULL/SUB), `unitree_sdk2py` (real DDS RPC `Client`), Isaac Lab (sim, runs in Docker), pytest, Jupyter (nbformat 4).

**Spec:** `docs/superpowers/specs/2026-05-28-g1d-sim-bridge-design.md`

**Constraints (from CLAUDE.md):** All imports at canonical top level of every module. No `try/except`-based imports and no `if`-based imports. (Runtime `try/except` at wire boundaries is fine.)

**Reference for the notebook:** model it on `test/test_zmq.ipynb` (same probe/case structure, same arm helpers).

---

## Execution Protocol — real-sim monitoring stages

Every stage is gated on a **real-sim end-to-end check** against `serve_g1d.yaml`,
observed in the sim log. Do not advance until the gate passes.

**Sim lifecycle (orchestrator-managed, container `sim-serve`, GPU 0, `--network host`):**

- Restart serve (needed after any `g1.py` edit — `serve` imports it once at boot):
  ```bash
  docker exec sim-serve bash -lc "pkill -f simulation_platform.cli; sleep 3"
  docker exec -d sim-serve bash -lc '/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli serve --config configs/scenes/serve_g1d.yaml > /workareas/simulation-platform/.sim_serve.log 2>&1'
  ```
- Wait for boot (poll, ~180s budget): log contains `Entering main loop` and `ZMQ ready`.
- Monitor (filtered — never stream raw Kit output): `grep -nE "\[g1-sim\]|Traceback|Error|ZMQ|main loop" .sim_serve.log | tail -40`
- Client commands run from the host (also `--network host`, so the sim's ZMQ is on `localhost:6000/6001/6002`): `PYTHONPATH=src python <script>`.

**Delegation:** dispatch an implementation subagent per stage (writes code + unit tests). Dispatch a separate verification subagent to drive the real sim (restart serve if needed, run the client script, grep the filtered log) and report pass/fail — this keeps verbose Kit logs out of the main context. Review diffs between stages.

**Stage 0 — Baseline harness (no code change).** Sim boots; a client connects to `:6001`, reads state, prints the 15 non-empty G1-D slots. Confirms the monitoring loop + current behavior before any change. Gate: probe prints joint q values.

**Stage 1 — Base over 6002 + hispeed (Tasks 1, 2, 3 + sim half of Task 5).** Implement constants, `agv_rpc`, the ZMQ `AgvClient`, and the `g1.py` 6002 ROUTER + hispeed changes. Unit tests (Tasks 2, 3) pass in-container. Restart serve. Gate (real sim):
  - log shows `ZMQ AGV RPC ROUTER on :6002`;
  - `AgvClient(...).Move(0.5,0,0,wait=True)` returns `0`;
  - streaming `Move(1.0,0,0,wait=False)` for ~3 s → log `[g1-sim] AGV | want: ...` and `root_xyz` x increases;
  - `read_state()["hispeed_state"]` present; `HeightAdjust(1.0)` stream → height (`.y`) increases.

**Stage 2 — Notebook + arm non-regression (Task 7).** Create `test/test_g1d_bridge.ipynb`. Run its cases against the running sim (or a script mirroring them). Gate (real sim): wave/move-body produce arm motion (`[g1-sim] APPLY lowcmd`), and arm behavior is unchanged vs Stage 0 (base moved off 6000 cleanly); base + lift work via the wrapper.

**Stage 3 — Hardware parity (Tasks 4, 6).** Real DDS `AgvClient` + `dds_zmq_bridge` changes. **Not sim-testable** (needs the robot). Gate: unit tests (mocked `_Call`) pass + `python -m py_compile` clean. Clearly hardware-only; do not block sim stages on it.

---

## File Structure

| File | Create/Modify | Responsibility |
| --- | --- | --- |
| `src/simulation_platform/bridge/g1_constants.py` | Modify | Add `AGV_RPC_PORT`, `kTopicHispeedState` |
| `src/simulation_platform/bridge/agv_rpc.py` | Create | Pure decode+clamp of an AGV RPC request → normalized command (shared sim/real, json-only, cheap to import) |
| `src/simulation_platform/client/__init__.py` | Create | New package marker |
| `src/simulation_platform/client/agv_client.py` | Create | Agent-side ZMQ `AgvClient` wrapper (Move/HeightAdjust, blocking + fire-and-forget), zmq-only deps |
| `src/simulation_platform/bridge/agv_client_dds.py` | Create | Real DDS `AgvClient` (Python port of the C++ header), used inside `run_g1_server` on hardware |
| `src/simulation_platform/robot/g1.py` | Modify | Sim: add 6002 `ROUTER`, apply via `agv_rpc.decode`, drop the old 6000 AGV branch + DDS agv sub, add `hispeed_state` to state |
| `src/simulation_platform/bridge/dds_zmq_bridge.py` | Modify | Real bridge: add 6002 `ROUTER` thread calling the DDS `AgvClient`, forward `rt/hispeed_state` into the ZMQ state stream |
| `test/test_g1d_bridge.ipynb` | Create | Interactive notebook: probe, wave hand, move body, drive base (status-return), lift + height feedback |
| `tests/bridge/test_agv_rpc.py` | Create | Unit tests for decode+clamp |
| `tests/client/test_agv_client.py` | Create | Unit tests for the ZMQ wrapper against a real in-process ROUTER |
| `tests/bridge/test_agv_client_dds.py` | Create | Unit tests for the DDS client (mocked `_Call`) |

**Wire protocol (port 6002, `DEALER` → `ROUTER`):**
- Request frame (one JSON frame): `{"id": <int>, "api_id": 1001|1002, "parameter": "<json str>", "noreply": <bool>}`
  - `api_id 1001` → `parameter = '{"vx":..,"vy":..,"vyaw":..}'`; `api_id 1002` → `parameter = '{"data":..}'`
  - `noreply=true` ⇒ bridge applies but sends no reply (fire-and-forget); `noreply=false` ⇒ bridge replies.
- Reply frame: `{"id": <int>, "status": <int>, "data": "<json str>"}` (`status==0` success).
- Lift feedback: added to the 6001 `rt/lowstate` JSON as `data.hispeed_state = {"y": height_m, "z": vel_mps}` (read via the agent's existing state subscriber — `AgvClient` stays command-only, matching the real SDK).

---

## Task 1: Constants

**Files:**
- Modify: `src/simulation_platform/bridge/g1_constants.py`

- [ ] **Step 1: Add the new constants**

After the existing `kAgvMaxColumnVel = 0.0765` block (around line 39), add:

```python
# AGV RPC dedicated ZMQ port (request/response, DEALER<->ROUTER).
AGV_RPC_PORT = 6002

# Lift column feedback topic (real robot: DDS geometry_msgs Point32_,
# .y = height [m], .z = velocity [m/s]). In sim it is folded into the
# rt/lowstate JSON as data.hispeed_state = {"y":.., "z":..}.
kTopicHispeedState = "rt/hispeed_state"
```

- [ ] **Step 2: Verify it imports**

Run: `python -c "from simulation_platform.bridge.g1_constants import AGV_RPC_PORT, kTopicHispeedState; print(AGV_RPC_PORT, kTopicHispeedState)"`
(From repo root with `src` on `PYTHONPATH`, e.g. `PYTHONPATH=src python -c ...`.)
Expected: `6002 rt/hispeed_state`

- [ ] **Step 3: Commit**

```bash
git add src/simulation_platform/bridge/g1_constants.py
git commit -m "feat(g1d): add AGV RPC port + hispeed_state constants"
```

---

## Task 2: Shared AGV decode helper

**Files:**
- Create: `src/simulation_platform/bridge/agv_rpc.py`
- Test: `tests/bridge/test_agv_rpc.py`

- [ ] **Step 1: Write the failing test**

Create `tests/bridge/test_agv_rpc.py`:

```python
import json

import pytest

from simulation_platform.bridge.agv_rpc import decode_agv_request


def test_decode_move_clamps_to_limits():
    cmd = decode_agv_request(1001, json.dumps({"vx": 5.0, "vy": 1.0, "vyaw": -2.0}))
    assert cmd == {"kind": "move", "vx": 1.5, "vy": 1.0, "vyaw": -0.6}


def test_decode_move_passthrough_within_limits():
    cmd = decode_agv_request(1001, json.dumps({"vx": 0.3, "vy": 0.0, "vyaw": 0.2}))
    assert cmd == {"kind": "move", "vx": 0.3, "vy": 0.0, "vyaw": 0.2}


def test_decode_height_maps_normalized_to_mps():
    cmd = decode_agv_request(1002, json.dumps({"data": 1.0}))
    assert cmd["kind"] == "height"
    assert abs(cmd["vz_mps"] - 0.0765) < 1e-9


def test_decode_height_clamps_normalized():
    cmd = decode_agv_request(1002, json.dumps({"data": -3.0}))
    assert abs(cmd["vz_mps"] - (-0.0765)) < 1e-9


def test_decode_unknown_api_raises():
    with pytest.raises(ValueError):
        decode_agv_request(9999, "{}")
```

- [ ] **Step 2: Run test to verify it fails**

Run: `PYTHONPATH=src pytest tests/bridge/test_agv_rpc.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'simulation_platform.bridge.agv_rpc'`

- [ ] **Step 3: Write the implementation**

Create `src/simulation_platform/bridge/agv_rpc.py`:

```python
"""Pure decode + clamp of an AGV RPC request — shared by sim and real bridge.

json-only deps so it imports cheaply (no torch / isaaclab / zmq).
"""

from __future__ import annotations

import json

from simulation_platform.bridge.g1_constants import (
    kAgvMaxAngularVel,
    kAgvMaxColumnVel,
    kAgvMaxLinearVel,
    kApiIdAgvHeightAdjust,
    kApiIdAgvMove,
)


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def decode_agv_request(api_id: int, parameter: str) -> dict:
    """Decode an AGV RPC (api_id, parameter-json) into a normalized command.

    Returns one of:
      {"kind": "move",   "vx": float, "vy": float, "vyaw": float}   # clamped
      {"kind": "height", "vz_mps": float}                           # clamped
    Raises ValueError on an unknown api_id.
    """
    params = json.loads(parameter) if parameter else {}
    if api_id == kApiIdAgvMove:
        return {
            "kind": "move",
            "vx": _clamp(float(params.get("vx", 0.0)), -kAgvMaxLinearVel, kAgvMaxLinearVel),
            "vy": float(params.get("vy", 0.0)),  # ignored downstream (diff-drive)
            "vyaw": _clamp(float(params.get("vyaw", 0.0)), -kAgvMaxAngularVel, kAgvMaxAngularVel),
        }
    if api_id == kApiIdAgvHeightAdjust:
        norm = _clamp(float(params.get("data", 0.0)), -1.0, 1.0)
        return {"kind": "height", "vz_mps": norm * kAgvMaxColumnVel}
    raise ValueError(f"unknown agv api_id: {api_id}")
```

- [ ] **Step 4: Run test to verify it passes**

Run: `PYTHONPATH=src pytest tests/bridge/test_agv_rpc.py -v`
Expected: PASS (5 passed)

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/bridge/agv_rpc.py tests/bridge/test_agv_rpc.py
git commit -m "feat(g1d): shared AGV request decode+clamp helper"
```

---

## Task 3: Agent-side ZMQ `AgvClient` wrapper

**Files:**
- Create: `src/simulation_platform/client/__init__.py`
- Create: `src/simulation_platform/client/agv_client.py`
- Test: `tests/client/test_agv_client.py`

- [ ] **Step 1: Write the failing test**

Create `tests/client/test_agv_client.py`:

```python
import json
import threading

import zmq

from simulation_platform.client.agv_client import AgvClient


def _start_router(ctx, port):
    router = ctx.socket(zmq.ROUTER)
    router.bind(f"tcp://127.0.0.1:{port}")
    return router


def test_move_blocking_sends_frame_and_returns_status():
    ctx = zmq.Context()
    router = _start_router(ctx, 7811)
    ac = AgvClient(host="127.0.0.1", port=7811, ctx=ctx)
    ac.SetTimeout(2.0)

    box = {}
    th = threading.Thread(target=lambda: box.update(ret=ac.Move(0.3, 0.0, 0.2, wait=True)))
    th.start()

    ident, body = router.recv_multipart()
    frame = json.loads(body)
    assert frame["api_id"] == 1001
    assert frame["noreply"] is False
    assert json.loads(frame["parameter"]) == {"vx": 0.3, "vy": 0.0, "vyaw": 0.2}
    router.send_multipart([ident, json.dumps({"id": frame["id"], "status": 0, "data": ""}).encode()])

    th.join(2.0)
    assert box["ret"] == 0

    ac.close()
    router.close()
    ctx.term()


def test_move_fire_and_forget_returns_zero_without_reply():
    ctx = zmq.Context()
    router = _start_router(ctx, 7812)
    ac = AgvClient(host="127.0.0.1", port=7812, ctx=ctx)

    ret = ac.Move(0.1, 0.0, 0.0, wait=False)
    assert ret == 0

    ident, body = router.recv_multipart()
    frame = json.loads(body)
    assert frame["noreply"] is True

    ac.close()
    router.close()
    ctx.term()


def test_height_adjust_builds_data_param():
    ctx = zmq.Context()
    router = _start_router(ctx, 7813)
    ac = AgvClient(host="127.0.0.1", port=7813, ctx=ctx)

    ac.HeightAdjust(1.0, wait=False)
    ident, body = router.recv_multipart()
    frame = json.loads(body)
    assert frame["api_id"] == 1002
    assert json.loads(frame["parameter"]) == {"data": 1.0}

    ac.close()
    router.close()
    ctx.term()
```

- [ ] **Step 2: Run test to verify it fails**

Run: `PYTHONPATH=src pytest tests/client/test_agv_client.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'simulation_platform.client'`

- [ ] **Step 3: Write the package marker and implementation**

Create `src/simulation_platform/client/__init__.py` (empty file).

Create `src/simulation_platform/client/agv_client.py`:

```python
"""Agent-side ZMQ AgvClient wrapper.

Same public API as the real unitree_sdk2 g1 AgvClient (Move / HeightAdjust /
Init / SetTimeout), but the transport is a ZMQ DEALER to the bridge's ROUTER on
AGV_RPC_PORT. The real DDS AgvClient lives inside run_g1_server on hardware;
this wrapper is the agent-side analog of lerobot's ZMQ ChannelPublisher.

Each call sends one JSON frame {id, api_id, parameter, noreply}. With wait=True
(noreply=False) it blocks for the matching reply and returns the status code;
with wait=False it returns 0 immediately and the bridge sends no reply.
"""

from __future__ import annotations

import json

import zmq

from simulation_platform.bridge.g1_constants import (
    AGV_RPC_PORT,
    kApiIdAgvHeightAdjust,
    kApiIdAgvMove,
)

_TIMEOUT_STATUS = -1  # returned on reply timeout (mirrors a failed RPC)


class AgvClient:
    def __init__(self, host: str = "localhost", port: int = AGV_RPC_PORT,
                 ctx: zmq.Context | None = None):
        self._ctx = ctx if ctx is not None else zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.DEALER)
        self._sock.connect(f"tcp://{host}:{port}")
        self._timeout = 1.0
        self._next_id = 0

    def Init(self) -> None:
        """API-compat no-op (the real client registers its api ids here)."""

    def SetTimeout(self, timeout: float) -> None:
        self._timeout = timeout

    def _call(self, api_id: int, parameter: str, wait: bool) -> int:
        self._next_id += 1
        rid = self._next_id
        frame = {"id": rid, "api_id": api_id, "parameter": parameter, "noreply": not wait}
        self._sock.send(json.dumps(frame).encode("utf-8"))
        if not wait:
            return 0
        self._sock.setsockopt(zmq.RCVTIMEO, int(self._timeout * 1000))
        deadline_misses = 0
        while deadline_misses < 8:
            try:
                reply = json.loads(self._sock.recv().decode("utf-8"))
            except zmq.Again:
                return _TIMEOUT_STATUS
            if reply.get("id") == rid:
                return int(reply.get("status", _TIMEOUT_STATUS))
            deadline_misses += 1  # drop a stale reply, keep waiting
        return _TIMEOUT_STATUS

    def Move(self, vx: float, vy: float, vyaw: float, wait: bool = True) -> int:
        return self._call(kApiIdAgvMove,
                          json.dumps({"vx": vx, "vy": vy, "vyaw": vyaw}), wait)

    def HeightAdjust(self, vz: float, wait: bool = True) -> int:
        return self._call(kApiIdAgvHeightAdjust, json.dumps({"data": vz}), wait)

    def close(self) -> None:
        self._sock.close(linger=0)
```

- [ ] **Step 4: Run test to verify it passes**

Run: `PYTHONPATH=src pytest tests/client/test_agv_client.py -v`
Expected: PASS (3 passed)

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/client/__init__.py src/simulation_platform/client/agv_client.py tests/client/test_agv_client.py
git commit -m "feat(g1d): agent-side ZMQ AgvClient wrapper (Move/HeightAdjust, status-return)"
```

---

## Task 4: Real DDS `AgvClient` (Python port)

**Files:**
- Create: `src/simulation_platform/bridge/agv_client_dds.py`
- Test: `tests/bridge/test_agv_client_dds.py`

> Requires `unitree_sdk2py` importable in the test env (it is in the lerobot
> conda env). This client is used inside `run_g1_server` on hardware.

- [ ] **Step 1: Write the failing test**

Create `tests/bridge/test_agv_client_dds.py`:

```python
import json

from simulation_platform.bridge.agv_client_dds import AgvClient


def test_move_calls_api_1001_with_json(monkeypatch):
    ac = AgvClient.__new__(AgvClient)  # skip DDS channel init in __init__
    calls = []
    ac._Call = lambda api_id, parameter: (calls.append((api_id, parameter)), (0, ""))[1]
    assert ac.Move(0.3, 0.0, 0.2) == 0
    assert calls[0][0] == 1001
    assert json.loads(calls[0][1]) == {"vx": 0.3, "vy": 0.0, "vyaw": 0.2}


def test_height_adjust_calls_api_1002_with_data(monkeypatch):
    ac = AgvClient.__new__(AgvClient)
    calls = []
    ac._Call = lambda api_id, parameter: (calls.append((api_id, parameter)), (0, ""))[1]
    assert ac.HeightAdjust(-1.0) == 0
    assert calls[0][0] == 1002
    assert json.loads(calls[0][1]) == {"data": -1.0}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `PYTHONPATH=src pytest tests/bridge/test_agv_client_dds.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'simulation_platform.bridge.agv_client_dds'`

- [ ] **Step 3: Write the implementation**

Create `src/simulation_platform/bridge/agv_client_dds.py`:

```python
"""Real DDS AgvClient — Python port of unitree::robot::g1::AgvClient.

Mirrors unitree_sdk2/include/unitree/robot/g1/agv/g1_agv_client.hpp 1:1.
Used inside run_g1_server on hardware to drive the robot's chassis/lift.
"""

from __future__ import annotations

import json

from unitree_sdk2py.rpc.client import Client

AGV_SERVICE_NAME = "agv"
AGV_API_VERSION = "1.0.0.1"
ROBOT_API_ID_AGV_MOVE = 1001
ROBOT_API_ID_AGV_HEIGHT_ADJUST = 1002


class AgvClient(Client):
    def __init__(self):
        super().__init__(AGV_SERVICE_NAME, False)

    def Init(self) -> None:
        self._SetApiVerson(AGV_API_VERSION)
        self._RegistApi(ROBOT_API_ID_AGV_MOVE, 0)
        self._RegistApi(ROBOT_API_ID_AGV_HEIGHT_ADJUST, 0)

    def Move(self, vx: float, vy: float, vyaw: float) -> int:
        code, _ = self._Call(ROBOT_API_ID_AGV_MOVE,
                             json.dumps({"vx": vx, "vy": vy, "vyaw": vyaw}))
        return code

    def HeightAdjust(self, vz: float) -> int:
        code, _ = self._Call(ROBOT_API_ID_AGV_HEIGHT_ADJUST,
                             json.dumps({"data": vz}))
        return code
```

- [ ] **Step 4: Run test to verify it passes**

Run: `PYTHONPATH=src pytest tests/bridge/test_agv_client_dds.py -v`
Expected: PASS (2 passed)

- [ ] **Step 5: Commit**

```bash
git add src/simulation_platform/bridge/agv_client_dds.py tests/bridge/test_agv_client_dds.py
git commit -m "feat(g1d): real DDS AgvClient python port (used in run_g1_server)"
```

---

## Task 5: Sim bridge — 6002 ROUTER + hispeed feedback (`g1.py`)

**Files:**
- Modify: `src/simulation_platform/robot/g1.py`

> This is integration code that imports Isaac Lab and only runs inside the sim
> Docker; it is verified manually in Task 7 (notebook). Keep each edit minimal
> and reuse `agv_rpc.decode_agv_request`.

- [ ] **Step 1: Update imports**

In `g1.py`, replace the `_parse_agv_request` import usage by importing the shared helper and the new port. Change the constants import block (currently lines ~32-44) to also import `AGV_RPC_PORT`, and add a module import for the decoder. After the existing `from simulation_platform.bridge.dds_zmq_bridge import dict_to_lowcmd, lowstate_to_dict`, add:

```python
from simulation_platform.bridge.agv_rpc import decode_agv_request
```

Add `AGV_RPC_PORT` to the `from simulation_platform.bridge.g1_constants import (...)` list.

- [ ] **Step 2: Delete the local `_parse_agv_request` and `_clamp`**

Remove the `_clamp` (lines ~47-48) and `_parse_agv_request` (lines ~51-72) functions — their logic now lives in `agv_rpc.decode_agv_request`.

- [ ] **Step 3: Remove the sim DDS AGV subscriber**

Remove the `agv_sub` block (lines ~193-200: `def on_agv_request`, `agv_sub = None`, `if has_agv: agv_sub = ChannelSubscriber(...)`). The sim's AGV intake is now the ZMQ 6002 ROUTER; the sim has no DDS AGV client. Also remove the now-unused `Request_` import if nothing else uses it.

- [ ] **Step 4: Bind the 6002 ROUTER socket**

After the existing ZMQ setup (`zmq_cmd_pull.bind(...)` around line 210), add:

```python
    zmq_agv_router = zmq_ctx.socket(zmq.ROUTER)
    zmq_agv_router.bind(f"tcp://0.0.0.0:{AGV_RPC_PORT}")
    print(f"[g1-sim] ZMQ AGV RPC ROUTER on :{AGV_RPC_PORT}")
```

- [ ] **Step 5: Replace the 6000 AGV branch with a 6002 ROUTER drain**

In the main loop, delete the `elif topic == kTopicAgvRequest and has_agv:` branch from the 6000 pull handler (lines ~236-244) so 6000 only handles `rt/lowcmd`. Then, right after the 6000 recv `try/except` block, add a non-blocking drain of the AGV ROUTER:

```python
            # --- Read AGV RPC commands (port 6002) ---
            if has_agv:
                while True:
                    try:
                        ident, body = zmq_agv_router.recv_multipart(flags=zmq.NOBLOCK)
                    except zmq.Again:
                        break
                    frame = json.loads(body.decode("utf-8"))
                    status = 0
                    try:
                        cmd = decode_agv_request(int(frame["api_id"]), frame.get("parameter", ""))
                        if cmd["kind"] == "move":
                            latest_agv[0] = cmd["vx"]
                            latest_agv[1] = cmd["vy"]
                            latest_agv[2] = cmd["vyaw"]
                        else:
                            latest_agv[3] = cmd["vz_mps"]
                    except (ValueError, KeyError, json.JSONDecodeError):
                        status = 1
                    agv_recv_count += 1
                    if not frame.get("noreply", False):
                        reply = {"id": frame.get("id", 0), "status": status, "data": ""}
                        zmq_agv_router.send_multipart([ident, json.dumps(reply).encode("utf-8")])
```

- [ ] **Step 6: Add `hispeed_state` to the published state**

The lift target is integrated into `lift_pos_target[0]` and the lift velocity is `latest_agv[3]`. Just before the `state_dict = lowstate_to_dict(low_state)` line (around line 339), add the lift feedback to the JSON payload after it is built:

```python
            state_dict = lowstate_to_dict(low_state)
            if has_agv:
                lift_h = lift_pos_target[0] if lift_pos_target else 0.0
                state_dict["hispeed_state"] = {"y": float(lift_h), "z": float(latest_agv[3])}
```

- [ ] **Step 7: Close the ROUTER on shutdown**

In the `finally:` block (around line 358-362), add `zmq_agv_router.close()` alongside the other socket closes.

- [ ] **Step 8: Smoke-import the module's cheap deps**

The full module needs Isaac Lab, but confirm the new symbols resolve without syntax errors by byte-compiling:

Run: `python -m py_compile src/simulation_platform/robot/g1.py && echo OK`
Expected: `OK`

- [ ] **Step 9: Commit**

```bash
git add src/simulation_platform/robot/g1.py
git commit -m "feat(g1d): sim serves AGV over dedicated 6002 RPC + hispeed_state feedback"
```

---

## Task 6: Real bridge — 6002 ROUTER + hispeed forward (`dds_zmq_bridge.py`)

**Files:**
- Modify: `src/simulation_platform/bridge/dds_zmq_bridge.py`

> Hardware-parity path (`run_g1_server`). Not runnable without the robot;
> verified for import/compile only here. Mirrors the sim's 6002 contract but
> applies commands through the real DDS `AgvClient` and forwards real
> `rt/hispeed_state`.

- [ ] **Step 1: Update imports**

Add at the top of `dds_zmq_bridge.py` (with the other canonical imports):

```python
from simulation_platform.bridge.agv_client_dds import AgvClient
from simulation_platform.bridge.agv_rpc import decode_agv_request
from simulation_platform.bridge.g1_constants import AGV_RPC_PORT, kTopicHispeedState
```

(Add `AGV_RPC_PORT`, `kTopicHispeedState` to the existing g1_constants import if you prefer one import statement.)

- [ ] **Step 2: Add the AGV RPC server loop**

Add a module-level function:

```python
def agv_rpc_loop(agv_router: zmq.Socket, agv_client: AgvClient) -> None:
    """Serve the 6002 AGV RPC: ZMQ ROUTER -> real DDS AgvClient -> reply status."""
    while True:
        try:
            ident, body = agv_router.recv_multipart()
        except zmq.ContextTerminated:
            break
        frame = json.loads(body.decode("utf-8"))
        api_id = int(frame["api_id"])
        cmd = decode_agv_request(api_id, frame.get("parameter", ""))
        if cmd["kind"] == "move":
            status = agv_client.Move(cmd["vx"], cmd["vy"], cmd["vyaw"])
        else:
            # decode already converted to m/s; reconvert to normalized for the SDK
            status = agv_client.HeightAdjust(cmd["vz_mps"] / 0.0765)
        if not frame.get("noreply", False):
            reply = {"id": frame.get("id", 0), "status": int(status), "data": ""}
            agv_router.send_multipart([ident, json.dumps(reply).encode("utf-8")])
```

- [ ] **Step 3: Forward `rt/hispeed_state` into the state stream**

In `state_forward_loop`, extend the subscriber set so that when a hispeed message is available it is attached to `state_dict["hispeed_state"] = {"y": msg.y, "z": msg.z}` before the JSON is sent. Add a `hispeed_sub: ChannelSubscriber | None = None` parameter and, when present, `hs = hispeed_sub.Read(); if hs is not None: state_dict["hispeed_state"] = {"y": float(hs.y), "z": float(hs.z)}`.

- [ ] **Step 4: Wire it into `DDSZMQBridge.start()`**

When `self.agv` is true: create + `Init()` one `AgvClient`; create a `Point32_` subscriber on `kTopicHispeedState` and pass it into `state_forward_loop`; bind a `ROUTER` on `AGV_RPC_PORT`; start `agv_rpc_loop` in a daemon thread. Import `Point32_` at the top:

```python
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Point32_
```

- [ ] **Step 5: Verify it compiles**

Run: `python -m py_compile src/simulation_platform/bridge/dds_zmq_bridge.py && echo OK`
Expected: `OK`

- [ ] **Step 6: Commit**

```bash
git add src/simulation_platform/bridge/dds_zmq_bridge.py
git commit -m "feat(g1d): run_g1_server bridges AGV RPC to DDS AgvClient + forwards hispeed_state"
```

---

## Task 7: Interactive test notebook

**Files:**
- Create: `test/test_g1d_bridge.ipynb`

Model it on `test/test_zmq.ipynb` (same probe + per-case structure, same arm
helpers). Save as nbformat 4. The base now goes through the `AgvClient` wrapper
on 6002; lift height is read from `read_state()["hispeed_state"]`.

- [ ] **Step 1: Create the notebook with these cells**

**Cell 0 (markdown):**

```markdown
# Test G1-D two-port bridge (arms ZMQ + base AgvClient RPC)

Two interfaces, mirroring the real robot:
- **Arms / waist** — `rt/lowcmd` JSON on ZMQ **6000** (state on **6001**), unchanged lerobot payload. Slot layout = Unitree `G1DJointIndex` (waist 12/14, arms 15-28).
- **Base / lift** — the `AgvClient` wrapper on ZMQ **6002** (`DEALER`↔`ROUTER`): `Move(vx,vy,vyaw)` / `HeightAdjust(vz)` with status-return. Lift height/velocity comes back inside `rt/lowstate` as `hispeed_state {y:height_m, z:vel_mps}`.

`AgvClient.Move/HeightAdjust(..., wait=True)` blocks for the status code; `wait=False` is fire-and-forget (streaming).

Start the sim inside Docker:
```bash
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
  serve --config configs/scenes/serve_g1d.yaml
```
```

**Cell 1 (code):** setup + probe. Put the repo `src` on the path, import the wrapper, set up the arm sockets exactly like `test_zmq.ipynb`, and instantiate `AgvClient` on 6002.

```python
import json
import os
import sys
import time

import zmq

sys.path.insert(0, os.path.abspath(os.path.join(os.getcwd(), "..", "src")))
from simulation_platform.client.agv_client import AgvClient

SIM_IP = "localhost"
NUM_MOTORS = 29

JOINT_NAMES: list[str | None] = [
    None, None, None, None, None, None,
    None, None, None, None, None, None,
    "Yaw_Joint", None, "torso_Joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
]
IDX = {name: i for i, name in enumerate(JOINT_NAMES) if name}

ctx = zmq.Context.instance()

state_sock = ctx.socket(zmq.SUB)
state_sock.setsockopt(zmq.CONFLATE, 1)
state_sock.setsockopt(zmq.RCVTIMEO, 5000)
state_sock.setsockopt_string(zmq.SUBSCRIBE, "")
state_sock.connect(f"tcp://{SIM_IP}:6001")

cmd_sock = ctx.socket(zmq.PUSH)
cmd_sock.connect(f"tcp://{SIM_IP}:6000")

ac = AgvClient(host=SIM_IP, port=6002, ctx=ctx)
ac.SetTimeout(2.0)
ac.Init()


def read_state() -> dict:
    return json.loads(state_sock.recv().decode("utf-8"))["data"]


def make_lowcmd(positions, velocities=None, kp=60.0, kd=2.0) -> bytes:
    assert len(positions) == NUM_MOTORS
    if velocities is None:
        velocities = [0.0] * NUM_MOTORS
    motor_cmd = [
        {"mode": 1, "q": float(positions[i]), "dq": float(velocities[i]),
         "kp": kp, "kd": kd, "tau": 0.0}
        for i in range(NUM_MOTORS)
    ]
    return json.dumps({"topic": "rt/lowcmd",
                       "data": {"mode_pr": 0, "mode_machine": 0, "motor_cmd": motor_cmd}}).encode("utf-8")


def send_lowcmd(positions, velocities=None, kp=60.0, kd=2.0):
    cmd_sock.send(make_lowcmd(positions, velocities=velocities, kp=kp, kd=kd))


def upright_pose() -> list[float]:
    return [0.0] * NUM_MOTORS


state = read_state()
q = [m["q"] for m in state["motor_state"]][:NUM_MOTORS]
print(f"Got {len(state['motor_state'])} motor states; non-empty G1-D slots:")
for i, name in enumerate(JOINT_NAMES):
    if name:
        print(f"  [{i:2d}] {name:32s}  q = {q[i]:+.4f}")
print("hispeed_state:", state.get("hispeed_state"))
```

**Cell 2 (markdown):** `## Case 1 — Wave hand`

**Cell 3 (code):** identical to `test_zmq.ipynb` Case 1 (wave `left_elbow_joint`, hold shoulder, return to rest).

**Cell 4 (markdown):** `## Case 2 — Move body`

**Cell 5 (code):** identical to `test_zmq.ipynb` Case 2 (sweep `Yaw_Joint` + `torso_Joint`, center back).

**Cell 6 (markdown):**

```markdown
## Case 3 — Drive base via AgvClient (status-return)

First a few **blocking** calls (`wait=True`) to see the status code each returns, then a **fire-and-forget** stream (`wait=False`) at 20 Hz while holding the upper body upright via `rt/lowcmd`. Spec limits: `vx ∈ [-1.5, 1.5]`, `vyaw ∈ [-0.6, 0.6]`; the sim clamps.
```

**Cell 7 (code):**

```python
HZ = 20
POSE = upright_pose()
ARM_KP, ARM_KD = 80.0, 4.0

print("Blocking Move calls (status returned by the bridge):")
print("  forward :", ac.Move(0.5, 0.0, 0.0, wait=True))
print("  rotate  :", ac.Move(0.0, 0.0, 0.3, wait=True))
print("  halt    :", ac.Move(0.0, 0.0, 0.0, wait=True))


def drive(vx, vyaw, duration, label):
    print(f"  {label}: vx={vx:+.2f} vyaw={vyaw:+.2f} for {duration:.1f}s")
    t0 = time.time()
    while time.time() - t0 < duration:
        send_lowcmd(POSE, kp=ARM_KP, kd=ARM_KD)   # hold upright body
        ac.Move(vx, 0.0, vyaw, wait=False)         # stream chassis (fire-and-forget)
        time.sleep(1.0 / HZ)


drive(1.0, 0.0, 4.0, "forward")
drive(0.0, 0.0, 0.5, "halt")
drive(0.0, 0.6, 4.0, "rotate left (max)")
drive(0.0, 0.0, 0.5, "halt")
print("Done")
```

**Cell 8 (markdown):**

```markdown
## Case 4 — Lift + height feedback

Stream `HeightAdjust` and read the column height back from `read_state()["hispeed_state"]` (this is what the agent reads on the real robot too — the bridge forwards `rt/hispeed_state` into the state stream).
```

**Cell 9 (code):**

```python
HZ = 20
POSE = upright_pose()


def lift(vz_norm, duration, label):
    print(f"  {label}: vz_norm={vz_norm:+.2f} for {duration:.1f}s")
    t0 = time.time()
    while time.time() - t0 < duration:
        send_lowcmd(POSE, kp=80.0, kd=4.0)
        ac.HeightAdjust(vz_norm, wait=False)
        time.sleep(1.0 / HZ)
    hs = read_state().get("hispeed_state", {})
    print(f"    -> height={hs.get('y'):+.4f} m  vel={hs.get('z'):+.4f} m/s")


lift(1.0, 3.0, "raise (max)")
lift(0.0, 0.5, "hold")
lift(-1.0, 3.0, "lower (max)")
lift(0.0, 0.5, "stop")
print("Done")
```

**Cell 10 (code):**

```python
state_sock.close()
cmd_sock.close()
ac.close()
```

- [ ] **Step 2: Validate the notebook is well-formed**

Run: `python -c "import nbformat; nb=nbformat.read('test/test_g1d_bridge.ipynb', as_version=4); nbformat.validate(nb); print('cells:', len(nb.cells))"`
Expected: `cells: 11`

- [ ] **Step 3: Commit**

```bash
git add test/test_g1d_bridge.ipynb
git commit -m "test(g1d): interactive two-port bridge notebook (arms + AgvClient base)"
```

---

## Task 8: Manual integration verification

**Files:** none (manual run)

- [ ] **Step 1: Bring up the sim**

In the sim Docker:
```bash
/workspace/isaaclab/isaaclab.sh -p -m simulation_platform.cli \
  serve --config configs/scenes/serve_g1d.yaml
```
Expected sim log lines: `ZMQ ready (state PUB :6001, cmd PULL :6000)` and `ZMQ AGV RPC ROUTER on :6002`.

- [ ] **Step 2: Run the notebook cells in order (lerobot env)**

- Cell 1 probe prints the 15 non-empty G1-D slots and a `hispeed_state` dict (not `None`).
- Case 1 / Case 2: arm/waist motion (unchanged behavior vs `test_zmq.ipynb`).
- Case 3: blocking `Move` prints `0`; fire-and-forget drive moves the base (watch `root_xyz` in the sim log change); rotate yaws the base.
- Case 4: `height` readback increases while raising and decreases while lowering; `vel` is `±0.0765` while moving, `0` when stopped.

- [ ] **Step 3: Confirm arms still work via the untouched lerobot path**

The arm cells use only `rt/lowcmd` on 6000 — confirm they behave exactly as in `test_zmq.ipynb` (no regression from moving AGV off 6000).

---

## Self-Review

**Spec coverage:**
- Two-port split (arms 6000/6001 untouched; base 6002 RPC) → Tasks 5, 7.
- Agent-side `AgvClient` wrapper, identical API, blocking + fire-and-forget status-return → Task 3.
- Real DDS `AgvClient` hosted in `run_g1_server` → Tasks 4, 6.
- `hispeed_state` feedback on the 6001 stream → Tasks 5 (sim), 6 (real), read in Task 7.
- Constants (`AGV_RPC_PORT`, `kTopicHispeedState`) → Task 1.
- Shared decode+clamp helper → Task 2 (used by 5 and 6).
- Interactive notebook modeled on `test_zmq.ipynb` → Task 7; manual verification → Task 8.
- Scope: low-level base only; nav deferred (no task — intentionally out of scope).

**Placeholder scan:** no TBD/TODO; every code/test step has complete content.

**Type consistency:** wire frame `{id, api_id, parameter, noreply}` / reply `{id, status, data}` used identically in Task 3 (client), Task 5 (sim ROUTER), Task 6 (real ROUTER). `decode_agv_request` return shape (`{"kind":"move"|"height", ...}`) consumed identically in Tasks 5 and 6. `AGV_RPC_PORT`/`kTopicHispeedState` defined in Task 1 and imported everywhere after. `hispeed_state {"y","z"}` written in Tasks 5/6 and read in Task 7.

**Note (revises spec §3.1):** `AgvClient` is command-only (`Move`/`HeightAdjust`); lift height is read from the state stream (`read_state()["hispeed_state"]`), matching the real robot where height is a separate feedback channel, not part of `AgvClient`. No `GetHeight()` method.
