"""Stage-0 / regression probe: read one rt/lowstate frame off ZMQ :6001 and
print the non-empty G1-D slots + any hispeed_state. Run against a live sim.

Usage (host or container, --network host so the sim is on localhost):
    PYTHONPATH=src python test/sim_checks/probe_state.py
"""

import json

import zmq

JOINT_NAMES = {
    12: "Yaw_Joint", 14: "torso_Joint",
    15: "left_shoulder_pitch_joint", 18: "left_elbow_joint",
    22: "right_shoulder_pitch_joint", 25: "right_elbow_joint",
}

ctx = zmq.Context.instance()
sock = ctx.socket(zmq.SUB)
sock.setsockopt(zmq.CONFLATE, 1)
sock.setsockopt(zmq.RCVTIMEO, 5000)
sock.setsockopt_string(zmq.SUBSCRIBE, "")
sock.connect("tcp://localhost:6001")

data = json.loads(sock.recv().decode("utf-8"))["data"]
ms = data["motor_state"]
print(f"motor_state count: {len(ms)}")
for i, name in JOINT_NAMES.items():
    print(f"  [{i:2d}] {name:28s} q = {ms[i]['q']:+.4f}")
print("hispeed_state:", data.get("hispeed_state", "<absent>"))
sock.close()
