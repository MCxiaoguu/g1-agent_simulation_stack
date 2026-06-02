"""Derive a sensor's mount pose from a URDF kinematic chain (Kit-free).

The G1's lidar + camera bolt onto a neck link the URDF tilts ~-0.74 rad, so the real
mid360 ends up pitched ~-0.70 and offset from where a naive "0.5 m above the pelvis"
would put it. Rather than hard-code that pose in the sim, we read the SAME URDF the
agent's robot_state_publisher uses and compute base_link -> sensor_link with all joints
at 0 — so the sim sensor sits exactly where the real robot's kinematics put it, and it
self-corrects if the URDF ever changes.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

import numpy as np


def _rpy_to_R(r: float, p: float, y: float) -> np.ndarray:
    """URDF rpy (Rz(yaw) @ Ry(pitch) @ Rx(roll))."""
    cr, sr, cp, sp, cy, sy = (np.cos(r), np.sin(r), np.cos(p),
                              np.sin(p), np.cos(y), np.sin(y))
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def link_transform(urdf_path: str, base_link: str, sensor_link: str):
    """Return (translation_xyz, quat_wxyz) of `sensor_link` relative to `base_link`, with
    every joint at its zero position, parsed from `urdf_path`. Raises if no fixed/movable
    joint chain connects them."""
    root = ET.parse(urdf_path).getroot()
    # child_link -> (parent_link, origin xyz, origin rpy)
    by_child: dict[str, tuple[str, list[float], list[float]]] = {}
    for j in root.findall("joint"):
        child = j.find("child").get("link")
        parent = j.find("parent").get("link")
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split())] if o is not None else [0.0, 0.0, 0.0]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split())] if o is not None else [0.0, 0.0, 0.0]
        by_child[child] = (parent, xyz, rpy)

    # Walk sensor_link -> base_link, collecting each joint's local transform.
    chain: list[tuple[list[float], list[float]]] = []
    link = sensor_link
    while link != base_link:
        if link not in by_child:
            raise RuntimeError(
                f"URDF {urdf_path!r}: no joint chain from {base_link!r} to {sensor_link!r} "
                f"(stuck at {link!r})"
            )
        parent, xyz, rpy = by_child[link]
        chain.append((xyz, rpy))
        link = parent
    chain.reverse()  # base -> sensor

    T = np.eye(4)
    for xyz, rpy in chain:
        M = np.eye(4)
        M[:3, :3] = _rpy_to_R(*rpy)
        M[:3, 3] = xyz
        T = T @ M

    t = T[:3, 3]
    R = T[:3, :3]
    qw = float(np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0)
    if qw > 1e-8:
        qx = float((R[2, 1] - R[1, 2]) / (4.0 * qw))
        qy = float((R[0, 2] - R[2, 0]) / (4.0 * qw))
        qz = float((R[1, 0] - R[0, 1]) / (4.0 * qw))
    else:  # 180deg edge case (not hit by the G1 sensor mounts); fall back to axis extraction
        qx = float(np.sqrt(max(0.0, (R[0, 0] + 1.0) / 2.0)))
        qy = float(np.sqrt(max(0.0, (R[1, 1] + 1.0) / 2.0)))
        qz = float(np.sqrt(max(0.0, (R[2, 2] + 1.0) / 2.0)))
    return (float(t[0]), float(t[1]), float(t[2])), (qw, qx, qy, qz)
