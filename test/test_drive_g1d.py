"""Drive test for G1-D — uses the AGV (chassis + lift) ZMQ path."""

import json
import time

import zmq

SIM_IP = "localhost"
AGV_TOPIC = "rt/api/agv/request"
AGV_API_MOVE = 1001     # Unitree spec, g1_agv_api.hpp
AGV_API_HEIGHT = 1002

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


def send_move(vx, vy, vyaw):
    """Move(vx, vy, vyaw) per Unitree spec — flat JSON, vy ignored, units m/s and rad/s."""
    cmd_sock.send(json.dumps({
        "topic": AGV_TOPIC,
        "data": {"api_id": AGV_API_MOVE,
                 "parameter": json.dumps({"vx": vx, "vy": vy, "vyaw": vyaw})},
    }).encode("utf-8"))


def send_height(vz_normalized):
    """HeightAdjust(vz) — vz normalized in [-1, 1], maps linearly to ±76.5 mm/s."""
    cmd_sock.send(json.dumps({
        "topic": AGV_TOPIC,
        "data": {"api_id": AGV_API_HEIGHT,
                 "parameter": json.dumps({"data": vz_normalized})},
    }).encode("utf-8"))


# Drain a state so we know sim is alive.
_ = read_state()
print("Sim alive; starting drive sequence")

HZ = 20


def drive(vx, vy, vyaw, duration, label):
    print(f"  {label}: vx={vx:+.2f} vy={vy:+.2f} vyaw={vyaw:+.2f} for {duration}s")
    t0 = time.time()
    while time.time() - t0 < duration:
        send_move(vx, vy, vyaw)
        time.sleep(1.0 / HZ)


def lift(vz, duration, label):
    print(f"  {label}: vz={vz:+.3f} m/s for {duration}s")
    t0 = time.time()
    while time.time() - t0 < duration:
        send_height(vz)
        time.sleep(1.0 / HZ)


drive( 0.5,  0.0,  0.0, 3.0, "forward")
drive( 0.0,  0.0,  0.0, 0.5, "halt")
drive(-0.5,  0.0,  0.0, 3.0, "backward")
drive( 0.0,  0.0,  0.0, 0.5, "halt")
drive( 0.0,  0.0,  0.5, 3.0, "rotate left (CCW)")
drive( 0.0,  0.0,  0.0, 0.5, "halt")

lift( 1.0, 3.0, "raise lift max")
lift( 0.0, 0.5, "hold")
lift(-1.0, 3.0, "lower lift max")
lift( 0.0, 0.5, "stop")

print("\nDone")
state_sock.close()
cmd_sock.close()
ctx.term()
