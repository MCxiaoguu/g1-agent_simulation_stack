# G1-D Sim Bridge — Mobile-Manipulation Interface Parity

**Date:** 2026-05-28
**Status:** Design — pending review
**Author:** hanyanggu (with Claude)

## 1. Goal & Motivation

Make the Isaac Sim G1-D expose the **exact same control interface as the real
robot**, so an agent developed against the sim transfers to hardware with **zero
code change**. The only sim-vs-real difference an agent author sees is the
transport-init line (the ZMQ bridge host), exactly as lerobot already does for
the arms today.

G1-D is a **mobile-manipulation** platform, and — verified against the official
SDK docs, the installed C++ headers (`/usr/local/include/unitree/robot/g1/agv/`),
and the Python SDK (`unitree_sdk2py`) — its control is **split across two
interfaces**:

| Body half | Real-robot interface | Wire |
| --- | --- | --- |
| Upper (arms + 2-DoF waist + dex3 hands) | `LowCmd_`/`LowState_`, 29-slot `G1DJointIndex` | DDS `rt/lowcmd` / `rt/lowstate` |
| Lower (2 wheels + lift column) | `AgvClient` RPC — `Move(vx,vy,vyaw)` (api 1001), `HeightAdjust(vz)` (api 1002) | DDS RPC `rt/api/agv/{request,response}`; lift feedback `rt/hispeed_state` |

G1-D has **no bipedal locomotion**, so G1's high-level `LocoClient` does not
apply. The upper-body 29-slot layout is identical to G1 (legs 0–11 and WaistRoll
13 are "invalid" placeholders; waist yaw=12, waist pitch=14, arms=15–28).

This split is **ground truth from the real robot**, not a design choice. The sim
must mirror both interfaces.

## 2. Architecture

A single bridge process exposes **two independent subsystems on separate ports**,
mirroring the existing lerobot `agent ⇄ run_g1_server` pattern (where the agent
holds a thin ZMQ client and the real DDS publisher lives inside the bridge). We
repeat that pattern for the base.

```
        ┌──────────── AGENT  (identical code, sim OR real) ────────────┐
        │  arms : lerobot UnitreeG1 / ChannelPublisher("rt/lowcmd")    │  ← UNTOUCHED
        │  base : AgvClient(zmq).Move(vx,vy,vyaw) / HeightAdjust(vz)   │  ← new thin wrapper
        └─────┬──────────────────────────────────────┬────────────────┘
        ZMQ 6000/6001  (arms, lerobot payload AS-IS)  ZMQ 6002 (base RPC, DEALER↔ROUTER)
              │                                        │
   ┌──────────┴────────────────────────────────────────┴───────────────┐
   │  run_g1_server  (REAL robot)          │   g1.py in-proc  (SIM)       │
   │  arms: ZMQ ↔ DDS rt/lowcmd  (as-is)   │   arms: ZMQ → Isaac joints   │
   │  base: ZMQ → REAL DDS AgvClient       │   base: ZMQ → Isaac wheels/  │
   │         → rt/api/agv → robot base     │         lift (+ hispeed back)│
   │         ← real status code            │         ← status code        │
   └────────────────────────────────────────────────────────────────────┘
```

Key properties:

- **Upper body: zero changes.** lerobot's `UnitreeG1` and its
  `unitree_sdk2_socket` ZMQ `ChannelPublisher`/`ChannelSubscriber` talk to
  6000/6001 exactly as today. Full lerobot compatibility preserved.
- **Lower body: one new port (6002)** carrying a request/response RPC. The agent
  holds a thin ZMQ `AgvClient` wrapper with the same `Move`/`HeightAdjust` API as
  the real SDK class.
- **The genuine SDK `AgvClient` still runs on hardware** — it lives *inside*
  `run_g1_server` (the bridge), exactly like the real DDS arm publisher already
  does. No fidelity loss; the wrapper is the agent-side analog of lerobot's ZMQ
  `ChannelPublisher`.
- **Status-return is part of the protocol.** Port 6002 is a true RPC: the bridge
  replies with the status code (the real `AgvClient` return value on hardware; a
  sim-generated code in sim). The agent wrapper supports **both** modes and the
  choice is client-side:
  - *blocking*: send, wait for the matching reply, return the status code;
  - *fire-and-forget*: send, return `0` immediately (don't read the reply).

## 3. Components

### 3.1 `AgvClient` — agent-side ZMQ wrapper (new)

Thin client with the **identical public API** to the real SDK `AgvClient` so
agent code is byte-identical sim↔real:

- `Init()`, `SetTimeout(timeout: float)`
- `Move(vx: float, vy: float, vyaw: float, wait: bool = True) -> int`
- `HeightAdjust(vz: float, wait: bool = True) -> int`
- `GetHeight() -> tuple[float, float]` — latest `(height_m, velocity_mps)` from
  the feedback stream (see 3.5)

Wire (port 6002, ZMQ `DEALER` → bridge `ROUTER`): each call sends a small JSON
frame `{"id": <uint>, "api_id": 1001|1002, "parameter": "<json>"}` where
`parameter` is the same JSON the real SDK builds (`{"vx","vy","vyaw"}` for Move,
`{"data": vz}` for HeightAdjust). In blocking mode the wrapper waits (up to
`timeout`) for a reply `{"id": <uint>, "status": <int>, "data": "<json>"}` whose
`id` matches, and returns `status`; on timeout it returns a timeout error code.
In fire-and-forget mode it returns `0` after send.

`DEALER`/`ROUTER` (not `REQ`/`REP`) is used so fire-and-forget sends don't force
lockstep, and replies can be matched by `id`.

The `wait` flag is the **client-side defer switch** the user asked for: the
round-trip is always available; the agent decides per call whether to consume it.

### 3.2 Real DDS `AgvClient` — Python port (new)

~25-line faithful port of the C++ `unitree::robot::g1::AgvClient`, used **inside
`run_g1_server` on hardware** (and available for direct-DDS use if ever wanted).
Subclasses `unitree_sdk2py.rpc.client.Client`:

```python
import json
from unitree_sdk2py.rpc.client import Client

AGV_SERVICE_NAME = "agv"
AGV_API_VERSION  = "1.0.0.1"
ROBOT_API_ID_AGV_MOVE          = 1001
ROBOT_API_ID_AGV_HEIGHT_ADJUST = 1002

class AgvClient(Client):
    def __init__(self):
        super().__init__(AGV_SERVICE_NAME, False)
    def Init(self):
        self._SetApiVerson(AGV_API_VERSION)
        self._RegistApi(ROBOT_API_ID_AGV_MOVE, 0)
        self._RegistApi(ROBOT_API_ID_AGV_HEIGHT_ADJUST, 0)
    def Move(self, vx, vy, vyaw):
        code, _ = self._Call(ROBOT_API_ID_AGV_MOVE,
                             json.dumps({"vx": vx, "vy": vy, "vyaw": vyaw}))
        return code
    def HeightAdjust(self, vz):
        code, _ = self._Call(ROBOT_API_ID_AGV_HEIGHT_ADJUST,
                             json.dumps({"data": vz}))
        return code
```

This is the piece the Python SDK is missing (it ships `g1/loco`, `g1/arm`,
`g1/audio` but no `g1/agv`).

### 3.3 Bridge — real robot (`bridge/dds_zmq_bridge.py`, the run_g1_server analog)

- **Arms: unchanged** (ZMQ ↔ DDS `rt/lowcmd`/`rt/lowstate`, dex3 as-is).
- **Base: new.** Add a `ROUTER` socket on 6002. Hold one real DDS `AgvClient`
  (§3.2), `Init()` once. For each request frame, dispatch by `api_id` →
  `ac.Move(...)` / `ac.HeightAdjust(...)`, reply with `{id, status, data}`.
- **Feedback: new.** Subscribe DDS `rt/hispeed_state` (`Point32_`) and forward
  height/velocity to the agent (see 3.5).

### 3.4 Bridge — sim (`robot/g1.py`)

- **Arms: unchanged** (in-process ZMQ on 6000/6001 → Isaac joints).
- **Base: move off the 6000 multiplex onto a dedicated 6002 `ROUTER`.** Remove
  the current `kTopicAgvRequest` branch from the 6000 command loop; instead read
  base RPC frames on 6002, parse `(api_id, parameter)` into
  `latest_agv = [vx, vy, vyaw, vz]` (existing `_parse_agv_request` logic, incl.
  mechanical clamping), apply to Isaac wheels/lift (existing diff-drive + lift
  integration), and reply `{id, status: 0, data: ""}` (or an error status for an
  unknown `api_id`/bad parameter).
- **Feedback: new.** Publish lift height/velocity (see 3.5).

### 3.5 Lift feedback (`rt/hispeed_state`)

Real robot streams column state on DDS `rt/hispeed_state` as `Point32_` with
`.y = height (m)`, `.z = velocity (m/s)`. The sim computes these from the lift
joints (`LZ_mt_Joint`/`LZ_it_Joint`) and exposes them. **Decision:** carry
feedback on the existing 6001 state stream as an added `hispeed_state: {y, z}`
field (it is streaming telemetry, well-suited to the lossy/conflated state PUB);
the agent `AgvClient.GetHeight()` reads it from there. On hardware the bridge
fills the same field from the DDS `rt/hispeed_state` subscription.

### 3.6 Constants (`bridge/g1_constants.py`)

Already has AGV ids/limits (`kApiIdAgvMove=1001`, `kApiIdAgvHeightAdjust=1002`,
`kAgvMaxLinearVel=1.5`, `kAgvMaxAngularVel=0.6`, `kAgvMaxColumnVel=0.0765`). Add:

- `AGV_RPC_PORT = 6002`
- `kTopicHispeedState = "rt/hispeed_state"`

## 4. Data Flow (sim) — concrete

```
# base move, blocking
agent: ac.Move(0.3, 0.0, 0.2, wait=True)
   → DEALER send {id:7, api_id:1001, parameter:'{"vx":0.3,"vy":0.0,"vyaw":0.2}'}  ──:6002──►
sim: ROUTER recv → _parse_agv_request → latest_agv=[0.3,0,0.2,vz]
     main loop: diff-drive → wheel vel targets; (lift unchanged)
     ROUTER reply {id:7, status:0, data:""}                                       ──:6002──►
agent: match id 7 → Move returns 0

# lift + feedback
agent: ac.HeightAdjust(1.0, wait=False)  → send {id:8, api_id:1002, parameter:'{"data":1.0}'}; return 0
sim:   latest_agv[3] = 1.0*0.0765; lift target integrates vz; replies (ignored by agent)
sim:   state PUB :6001 {topic:"rt/lowstate", data:{motor_state:[...], hispeed_state:{y:0.05,z:0.0765}}}
agent: ac.GetHeight() → (0.05, 0.0765)

# arms — entirely unchanged lerobot path on :6000/:6001
```

## 5. Error Handling

- **Timeout (blocking):** no reply within `SetTimeout` → return a timeout error
  code (mirror `RPC_ERR_CLIENT_API_TIMEOUT`); fire-and-forget returns `0`.
- **Velocity clamping:** sim clamps `vx∈[-1.5,1.5]`, `vyaw∈[-0.6,0.6]`,
  column vel `= data*0.0765` (matches real firmware; existing logic).
- **Unknown `api_id` / malformed parameter on 6002:** reply non-zero status; do
  not crash the loop.
- **Arms path:** unchanged (CRC etc. as today).

## 6. Scope

**In scope (now):**
- Low-level base velocity (`Move`) + lift (`HeightAdjust`) + `hispeed_state`
  feedback, over a dedicated 6002 RPC with status-return.
- Thin agent-side ZMQ `AgvClient` (identical API, blocking + fire-and-forget).
- Real DDS `AgvClient` Python port, hosted inside `run_g1_server` on hardware.
- Two-port bridge in both sim (`g1.py`) and real (`dds_zmq_bridge.py`).

**Out of scope (deferred, cleanly extensible):**
- High-level Slamware nav (`/api/core/motion/...`: go-to-POI, SLAM, planning).
  This is proprietary firmware on the chassis SLAMTEC PC — not runnable against
  Isaac Sim. A future sim-side HTTP shim would speak that API and drive **this**
  low-level base underneath; the low-level layer never has to be redone.
- RPC lease/priority semantics (AGV uses no lease).

## 7. Testing

- **Unit:** `AgvClient` wrapper builds correct frames and parses status;
  blocking vs fire-and-forget behavior; bridge maps `(api_id, parameter)` →
  velocity/lift correctly and replies status; clamping.
- **Integration (sim):** bring up `serve_g1d.yaml`; a script drives arms via the
  unchanged lerobot path **and** base via `AgvClient`; assert the robot
  translates/rotates/lifts and that `GetHeight()` tracks the lift. Extend
  `test/test_zmq.ipynb` with a "move body via AgvClient" cell.
- **Parity:** the same agent script runs against real `run_g1_server` by changing
  only the bridge host; arms + base behave identically.

## 8. Implementation Constraints (from CLAUDE.md)

- All imports at canonical top level of each module.
- No `try/except`-based imports; no `if`-based imports.

## 9. Open / Default Decisions

- **Feedback channel:** default = added field on the 6001 state stream (vs a
  separate socket). Revisit only if telemetry/RPC coupling becomes a problem.
- **6002 wire format:** thin JSON `{id, api_id, parameter}` ⇄ `{id, status,
  data}` (the full `Request_`/`Response_` IDL stays *inside* the bridge's real
  DDS `AgvClient`, mirroring how lerobot keeps DDS inside `run_g1_server`).
- **Code sharing:** the `(api_id, parameter)` parse + clamp logic is shared
  between `g1.py` (sim apply) and `dds_zmq_bridge.py` (real DDS forward); keep it
  in one helper rather than duplicating.
