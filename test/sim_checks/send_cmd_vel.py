"""Send a cmd_vel to the sim's :6000 cmd port for N seconds (kinematic-drive test).

Run in the sim container (has zmq + isaac python):
    /workspace/isaaclab/_isaac_sim/python.sh test/sim_checks/send_cmd_vel.py --vx 0.3 --secs 4
"""

import argparse
import json
import time

import zmq

p = argparse.ArgumentParser()
p.add_argument("--vx", type=float, default=0.0)
p.add_argument("--vy", type=float, default=0.0)
p.add_argument("--vyaw", type=float, default=0.0)
p.add_argument("--secs", type=float, default=3.0)
p.add_argument("--host", default="127.0.0.1")
a = p.parse_args()

s = zmq.Context().socket(zmq.PUSH)
s.connect(f"tcp://{a.host}:6000")
t0 = time.time()
n = 0
while time.time() - t0 < a.secs:
    s.send(json.dumps({"topic": "cmd_vel", "data": {"vx": a.vx, "vy": a.vy, "vyaw": a.vyaw}}).encode())
    n += 1
    time.sleep(0.02)
print(f"sent {n} cmd_vel (vx={a.vx} vy={a.vy} vyaw={a.vyaw}) over {a.secs}s")
