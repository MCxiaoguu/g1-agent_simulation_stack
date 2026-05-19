"""Wave-hand test for G1-D — sends rt/lowcmd with correct G1DJointIndex slots."""

import json
import math
import time

import zmq

SIM_IP = "localhost"
NUM_MOTORS = 29

# Unitree G1DJointIndex layout (see /workareas/simulation-platform/src/simulation_platform/robot/g1d_cfg.py)
JOINT_NAMES = [None] * 12 + [
    "Yaw_Joint",                  # 12
    None,                         # 13
    "torso_Joint",                # 14
    "left_shoulder_pitch_joint",  # 15
    "left_shoulder_roll_joint",   # 16
    "left_shoulder_yaw_joint",    # 17
    "left_elbow_joint",           # 18
    "left_wrist_roll_joint",      # 19
    "left_wrist_pitch_joint",     # 20
    "left_wrist_yaw_joint",       # 21
    "right_shoulder_pitch_joint", # 22
    "right_shoulder_roll_joint",  # 23
    "right_shoulder_yaw_joint",   # 24
    "right_elbow_joint",          # 25
    "right_wrist_roll_joint",     # 26
    "right_wrist_pitch_joint",    # 27
    "right_wrist_yaw_joint",      # 28
]
IDX = {n: i for i, n in enumerate(JOINT_NAMES) if n}

ctx = zmq.Context()
state_sock = ctx.socket(zmq.SUB)
state_sock.setsockopt(zmq.CONFLATE, 1)
state_sock.setsockopt(zmq.RCVTIMEO, 5000)
state_sock.setsockopt_string(zmq.SUBSCRIBE, "")
state_sock.connect(f"tcp://{SIM_IP}:6001")

cmd_sock = ctx.socket(zmq.PUSH)
cmd_sock.setsockopt(zmq.CONFLATE, 1)
cmd_sock.connect(f"tcp://{SIM_IP}:6000")


def read_state():
    return json.loads(state_sock.recv().decode("utf-8"))["data"]


def send(positions, kp=60.0, kd=2.0):
    motor_cmd = [
        {"mode": 1, "q": float(positions[i]), "dq": 0.0, "kp": kp, "kd": kd, "tau": 0.0}
        for i in range(NUM_MOTORS)
    ]
    cmd_sock.send(json.dumps({
        "topic": "rt/lowcmd",
        "data": {"mode_pr": 0, "mode_machine": 0, "motor_cmd": motor_cmd},
    }).encode("utf-8"))


state = read_state()
base = [m["q"] for m in state["motor_state"]][:NUM_MOTORS]
print("Initial valid G1-D slots:")
for n in ("Yaw_Joint", "torso_Joint", "left_shoulder_pitch_joint",
          "left_elbow_joint", "right_elbow_joint"):
    print(f"  [{IDX[n]:2d}] {n:32s} q = {base[IDX[n]]:+.4f}")

DURATION = 6.0
HZ = 50
SHOULDER_PITCH = -1.2
ELBOW_AMP = 0.6
ELBOW_MID = 1.0
WAVE_HZ = 1.5

print(f"\nWaving left elbow (idx={IDX['left_elbow_joint']}) for {DURATION}s")
t0 = time.time()
last = t0
while time.time() - t0 < DURATION:
    t = time.time() - t0
    target = list(base)
    target[IDX["left_shoulder_pitch_joint"]] = SHOULDER_PITCH
    target[IDX["left_shoulder_roll_joint"]] = 0.3
    target[IDX["left_elbow_joint"]] = ELBOW_MID + ELBOW_AMP * math.sin(2 * math.pi * WAVE_HZ * t)
    send(target)
    if time.time() - last > 1.0:
        st = read_state()
        q_e = st["motor_state"][IDX["left_elbow_joint"]]["q"]
        q_s = st["motor_state"][IDX["left_shoulder_pitch_joint"]]["q"]
        print(f"  t={t:.1f}s | target_elbow={target[IDX['left_elbow_joint']]:+.3f} "
              f"actual_elbow={q_e:+.3f} | actual_sh_p={q_s:+.3f}")
        last = time.time()
    time.sleep(1.0 / HZ)

print("\nDone")
state_sock.close()
cmd_sock.close()
ctx.term()
