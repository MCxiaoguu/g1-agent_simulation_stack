"""Sim motion bridge — the agent's :9876 robot-bridge stand-in (kinematic-drive path).

On the real robot the agent's motion_mode_manager / planner connect to a TCP bridge on
:9876 (newline-delimited JSON) that turns velocity verbs into robot motion. For the sim we
provide the same socket here: {cmd:"motion", lx,ly,rx,ry} is forwarded to the sim over ZMQ
(topic "cmd_vel" on the existing :6000 cmd port) where g1.py applies it as a base velocity;
{cmd:"ping"} and {cmd:"speak"} get a dummy {"ok":true} (audio/health terminate here, never
reach the sim). The agent is unchanged — it just points bridge_host at this process.

Run (host or sim container, host network):
    python -m simulation_platform.bridge.sim_motion_bridge [--port 9876] [--sim-host 127.0.0.1]
"""

from __future__ import annotations

import argparse
import json
import socket
import threading

import zmq

from simulation_platform.bridge.g1_constants import LOWCMD_PORT


def _handle_client(conn: socket.socket, pub: zmq.Socket) -> None:
    buf = b""
    while True:
        data = conn.recv(65536)
        if not data:
            break
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            try:
                msg = json.loads(line.decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                conn.sendall(b'{"ok": false, "error": "bad json"}\n')
                continue
            if msg.get("cmd") == "motion":
                # Gamepad->base velocity, matching the real robot's Holosoma controller
                # (lerobot_bridge.send_motion_command feeds lx/ly/rx straight in as remote.*):
                #   ly = left-stick vertical  -> forward  (vx)
                #   lx = left-stick horizontal -> lateral  (vy)
                #   rx = right-stick horizontal -> yaw; downstream negates it (nav2point emits
                #        axes[2] = -wz/wz_lim), so CCW (+yaw) needs vyaw = -rx.
                vel = {
                    "vx": float(msg.get("ly", 0.0)),
                    "vy": float(msg.get("lx", 0.0)),
                    "vyaw": -float(msg.get("rx", 0.0)),
                }
                pub.send(json.dumps({"topic": "cmd_vel", "data": vel}).encode("utf-8"))
            conn.sendall(b'{"ok": true}\n')
    conn.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Sim motion bridge (:9876 -> ZMQ cmd_vel)")
    parser.add_argument("--port", type=int, default=9876)
    parser.add_argument("--sim-host", type=str, default="127.0.0.1")
    args = parser.parse_args()

    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUSH)
    pub.connect(f"tcp://{args.sim_host}:{LOWCMD_PORT}")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.port))
    srv.listen(8)
    print(f"[sim-motion-bridge] :{args.port} (TCP) -> cmd_vel ZMQ {args.sim_host}:{LOWCMD_PORT}", flush=True)
    while True:
        conn, _ = srv.accept()
        threading.Thread(target=_handle_client, args=(conn, pub), daemon=True).start()


if __name__ == "__main__":
    main()
