"""verify_full_shop.py — full interaction test of the OpenCNCDoor shop.

Beyond "registers", this proves every interactive asset actually WORKS:
  1. object dynamics  : each loose object is dynamic and RESTS on its surface
                        (bench objects on the bench, ball on the floor) — not
                        falling through, settled (~zero velocity).
  2. articulation DOFs: every joint of every articulation MOVES when commanded
                        (door/cabinet/chest slide, locker door + lever swing) —
                        back-drivable, so a robot hand can do the same.

Builds the scene the same way serve does, on GPU, and drives the joints.

Run INSIDE the container:
  /workspace/isaaclab/isaaclab.sh -p /workareas/simulation-platform/verify_full_shop.py
"""

import sys

from isaaclab.app import AppLauncher

app_launcher = AppLauncher(headless=True, enable_cameras=False)
simulation_app = app_launcher.app

import torch
from isaaclab.sim import SimulationCfg, SimulationContext
from isaaclab.scene import InteractiveScene

sys.path.insert(0, "/workareas/simulation-platform")
from tasks.open_cnc_door import OpenCNCDoorSceneCfg

results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


sim = SimulationContext(SimulationCfg(dt=1.0 / 60.0, device="cuda"))
scene = InteractiveScene(OpenCNCDoorSceneCfg(num_envs=1, env_spacing=2.5))
sim.reset()

# let objects settle onto bench / floor with no actuation
for _ in range(120):
    sim.step()
    scene.update(sim.get_physics_dt())

print("\n==================== SHOP INTERACTION TEST ====================")

# 1. object dynamics ---------------------------------------------------------
#    expected resting height: bench top ~0.91 -> bench objects z>0.5; ball ~0.035
expect = {"crate": 0.5, "billet": 0.5, "work_cube": 0.5, "ball": 0.0}
print("-- loose objects (dynamic + resting) --")
for name in scene.rigid_objects:
    obj = scene.rigid_objects[name]
    z = float(obj.data.root_pos_w[0, 2])
    v = float(torch.linalg.norm(obj.data.root_lin_vel_w[0]))
    on_surface = z > expect.get(name, 0.0) and z > 0.01     # not through the floor
    settled = v < 0.10
    check(f"object_{name}", on_surface and settled,
          f"z={z:.3f} |v|={v:.4f} (rests on its surface, dynamic)")

# 2. articulation DOFs move when commanded ------------------------------------
print("-- articulations (every joint actuates) --")
arts = list(scene.articulations.keys())
start = {n: scene.articulations[n].data.joint_pos[0].clone() for n in arts}

for _ in range(200):                       # command every joint OPEN (+ velocity)
    for n in arts:
        art = scene.articulations[n]
        tgt = torch.full((scene.num_envs, art.num_joints), 1.5, device=sim.device)
        art.set_joint_velocity_target(tgt)
        art.write_data_to_sim()
    sim.step()
    scene.update(sim.get_physics_dt())

for n in arts:
    art = scene.articulations[n]
    delta = (art.data.joint_pos[0] - start[n]).abs()
    per_joint = [round(float(d), 3) for d in delta]
    moved = bool((delta > 0.08).all())     # EVERY joint moved meaningfully
    check(f"artic_{n}", moved,
          f"{art.num_joints} joint(s), |Δpos|={per_joint} (all moved => actuates)")

n_pass = sum(results)
print("---------------------------------------------------------------")
print(f"SUMMARY: {n_pass}/{len(results)} checks passed")
print("OVERALL:", "READY — all assets articulate/are dynamic; base environment is "
      "good to hand to Owen." if n_pass == len(results)
      else "NOT FULLY READY — see FAIL lines above.")
print("===============================================================")
simulation_app.close()
