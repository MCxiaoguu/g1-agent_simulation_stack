"""Sim-side takeover of the G1's 14 arm joints.

SONIC's ROS2 wire has no upper-body joint-target field — the policy itself
always produces the arm commands. To test "arms controlled by something other
than the policy" (the regime that breaks gait controllers whose balance leans
on arm swing), the takeover happens here: the lowcmd arm position targets are
replaced before they reach the sim articulation, while lowstate keeps
reporting the TRUE arm state — exactly what the policy sees on hardware when
an external controller owns the arms.

Modes (env ARM_OVERRIDE_MODE):
  wave   smooth pseudo-random "waving in the air": per-joint sum of two
         incommensurate sinusoids around a raised-arm pose, seeded RNG.
  carry  static two-hand carry pose (forearms up, palms facing in) for
         holding an object against/between the hands.

Engages only after ARM_OVERRIDE_FILE appears (checked every 100 steps), and
blends in over ARM_OVERRIDE_RAMP_S sim-seconds to avoid a step disturbance.
ARM_WAVE_SEED (default 7) reseeds the wave trajectory.
"""

from __future__ import annotations

import math
import os
import random
from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
    from isaaclab.assets import Articulation

# Joint order below is the authoritative order for the param tables.
ARM_JOINT_NAMES = [
    "left_shoulder_pitch_joint", "right_shoulder_pitch_joint",
    "left_shoulder_roll_joint", "right_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "right_shoulder_yaw_joint",
    "left_elbow_joint", "right_elbow_joint",
    "left_wrist_roll_joint", "right_wrist_roll_joint",
    "left_wrist_pitch_joint", "right_wrist_pitch_joint",
    "left_wrist_yaw_joint", "right_wrist_yaw_joint",
]

# (center, amplitude) rad — all comfortably inside the URDF limits
# (shoulder_pitch [-3.09, 2.67]; roll L [-1.59, 2.25] / R mirrored;
#  elbow [-1.05, 2.09]; wrists ±1.6..2.0). Negative shoulder pitch = arm
# raised forward/up.
# Forearm/wrist-dominant wave: upper arms mildly raised, elbows and wrists do
# the waving — hands around shoulder height. Posture lessons from earlier
# runs: overhead arms (pitch ~ -2.0) topple the robot backward at gait onset;
# forward-horizontal arms (pitch -1.6) never fell but biased the gait into a
# backward crouching shuffle; a wide lateral V (roll 1.35) dropped it forward
# on the first step. Keeping the arm CoM near the torso is what lets the
# policy keep its normal forward gait.
WAVE_PARAMS = {
    "left_shoulder_pitch_joint": (-0.90, 0.20),
    "right_shoulder_pitch_joint": (-0.90, 0.20),
    "left_shoulder_roll_joint": (0.50, 0.20),
    "right_shoulder_roll_joint": (-0.50, 0.20),
    "left_shoulder_yaw_joint": (0.0, 0.20),
    "right_shoulder_yaw_joint": (0.0, 0.20),
    "left_elbow_joint": (1.10, 0.45),
    "right_elbow_joint": (1.10, 0.45),
    "left_wrist_roll_joint": (0.0, 0.50),
    "right_wrist_roll_joint": (0.0, 0.50),
    "left_wrist_pitch_joint": (0.0, 0.30),
    "right_wrist_pitch_joint": (0.0, 0.30),
    "left_wrist_yaw_joint": (0.0, 0.30),
    "right_wrist_yaw_joint": (0.0, 0.30),
}

# Static carry pose: forearms raised in front of the chest, slight outward
# shoulder roll so the palms bracket an object held between them.
CARRY_POSE = {
    "left_shoulder_pitch_joint": -0.20,
    "right_shoulder_pitch_joint": -0.20,
    "left_shoulder_roll_joint": 0.16,
    "right_shoulder_roll_joint": -0.16,
    "left_shoulder_yaw_joint": 0.0,
    "right_shoulder_yaw_joint": 0.0,
    "left_elbow_joint": 1.05,
    "right_elbow_joint": 1.05,
    "left_wrist_roll_joint": 0.0,
    "right_wrist_roll_joint": 0.0,
    "left_wrist_pitch_joint": 0.0,
    "right_wrist_pitch_joint": 0.0,
    "left_wrist_yaw_joint": 0.0,
    "right_wrist_yaw_joint": 0.0,
}


class ArmOverride:
    @staticmethod
    def from_env(articulation: Articulation) -> "ArmOverride | None":
        mode = os.environ.get("ARM_OVERRIDE_MODE")
        if not mode:
            return None
        if mode not in ("wave", "carry"):
            raise ValueError(f"ARM_OVERRIDE_MODE must be wave|carry, got {mode!r}")
        return ArmOverride(
            articulation,
            mode,
            trigger_file=os.environ.get("ARM_OVERRIDE_FILE"),
            ramp_s=float(os.environ.get("ARM_OVERRIDE_RAMP_S", "3.0")),
            seed=int(os.environ.get("ARM_WAVE_SEED", "7")),
        )

    def __init__(self, articulation: Articulation, mode: str,
                 trigger_file: str | None, ramp_s: float, seed: int):
        ids, names = articulation.find_joints(ARM_JOINT_NAMES, preserve_order=True)
        if list(names) != ARM_JOINT_NAMES:
            raise RuntimeError(f"arm joint lookup mismatch: {names}")
        dev = articulation.device
        self._idx = torch.tensor(ids, dtype=torch.long, device=dev)
        self._mode = mode
        self._trigger_file = trigger_file
        self._ramp_s = ramp_s
        self._engaged_t = None  # sim time when the trigger fired
        self._check = 0

        if mode == "wave":
            params = WAVE_PARAMS
        else:
            params = {n: (q, 0.0) for n, q in CARRY_POSE.items()}
        rng = random.Random(seed)
        c, a, w1, p1, w2, p2 = [], [], [], [], [], []
        for n in ARM_JOINT_NAMES:
            center, amp = params[n]
            c.append(center)
            a.append(amp)
            w1.append(2 * math.pi * rng.uniform(0.25, 0.7))
            p1.append(rng.uniform(0, 2 * math.pi))
            w2.append(2 * math.pi * rng.uniform(0.25, 0.7))
            p2.append(rng.uniform(0, 2 * math.pi))
        self._c = torch.tensor(c, device=dev)
        self._a = torch.tensor(a, device=dev)
        self._w1 = torch.tensor(w1, device=dev)
        self._p1 = torch.tensor(p1, device=dev)
        self._w2 = torch.tensor(w2, device=dev)
        self._p2 = torch.tensor(p2, device=dev)
        print(f"[ArmOverride] mode={mode} armed, trigger={trigger_file}, "
              f"ramp={ramp_s}s, seed={seed}", flush=True)

    def apply(self, target: torch.Tensor, sim_time: float) -> torch.Tensor:
        """Blend the override into a (1, num_joints) position-target tensor."""
        if self._engaged_t is None:
            if self._trigger_file is None:
                return target
            self._check += 1
            if self._check % 100 != 0 or not os.path.exists(self._trigger_file):
                return target
            self._engaged_t = sim_time
            print(f"[ArmOverride] ENGAGED ({self._mode}) at sim t={sim_time:.2f}s — "
                  f"arms now external to the policy", flush=True)
        r = min(1.0, (sim_time - self._engaged_t) / max(self._ramp_s, 1e-6))
        q = self._c + self._a * (0.7 * torch.sin(self._w1 * sim_time + self._p1)
                                 + 0.3 * torch.sin(self._w2 * sim_time + self._p2))
        out = target.clone()
        out[0, self._idx] = (1.0 - r) * target[0, self._idx] + r * q
        return out
