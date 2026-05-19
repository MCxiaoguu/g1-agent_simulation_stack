#!/usr/bin/env python3
"""Raw ZMQ test — run outside Docker in lerobot conda env.

Usage: python test/test_zmq_raw.py [--host localhost]
"""

import argparse
import json
import time

import zmq


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="localhost")
    args = parser.parse_args()

    ctx = zmq.Context()

    # Subscribe to state
    state_sock = ctx.socket(zmq.SUB)
    state_sock.setsockopt(zmq.CONFLATE, 1)
    state_sock.setsockopt(zmq.RCVTIMEO, 5000)
    state_sock.connect(f"tcp://{args.host}:6001")
    state_sock.setsockopt_string(zmq.SUBSCRIBE, "")

    print(f"Connecting to {args.host}:6001...")
    try:
        payload = state_sock.recv()
        msg = json.loads(payload.decode())
        ms = msg["data"]["motor_state"]
        print(f"[OK] Received state: {len(ms)} motors")
        print(f"  q[0:5] = {[round(m['q'], 4) for m in ms[:5]]}")
        print(f"  imu quat = {msg['data']['imu_state']['quaternion']}")
    except zmq.Again:
        print("[FAIL] No state received in 5s")
        state_sock.close()
        ctx.term()
        return

    # Send a hold-pose command
    cmd_sock = ctx.socket(zmq.PUSH)
    cmd_sock.setsockopt(zmq.CONFLATE, 1)
    cmd_sock.connect(f"tcp://{args.host}:6000")

    positions = [m["q"] for m in ms]
    cmd = {
        "topic": "rt/lowcmd",
        "data": {
            "mode_pr": 0,
            "mode_machine": 0,
            "motor_cmd": [
                {"mode": 1, "q": positions[i] if i < len(positions) else 0.0,
                 "dq": 0.0, "kp": 50.0, "kd": 3.0, "tau": 0.0}
                for i in range(35)
            ],
        },
    }
    cmd_sock.send(json.dumps(cmd).encode())
    print("[OK] Sent hold-pose command")

    # Read back a few states
    time.sleep(0.5)
    for i in range(5):
        try:
            payload = state_sock.recv()
            msg = json.loads(payload.decode())
            q0 = msg["data"]["motor_state"][0]["q"]
            print(f"  state #{i+1}: q[0]={q0:.4f}")
        except zmq.Again:
            print(f"  state #{i+1}: timeout")
        time.sleep(0.2)

    state_sock.close()
    cmd_sock.close()
    ctx.term()
    print("Done")


if __name__ == "__main__":
    main()
