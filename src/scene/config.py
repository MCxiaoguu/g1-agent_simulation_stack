from __future__ import annotations

import yaml
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional


@dataclass
class RobotConfig:
    usd_path: str = ""
    urdf_path: str = ""
    cfg_path: str = ""
    prim_path: str = "/World/Robot"
    translation: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)


@dataclass
class SceneConfig:
    name: str
    asset_path: str
    instanceable: bool = True
    physics_dt: float = 1.0 / 60.0
    rendering_dt: float = 1.0 / 30.0
    headless: bool = True
    livestream: int = 0
    public_ip: str = "0.0.0.0"
    device: str = "cuda:0"
    up_axis_fix: bool = False
    robot: Optional[RobotConfig] = None
    extras: dict = field(default_factory=dict)


def load_config(path: Path) -> SceneConfig:
    with open(path) as f:
        raw = yaml.safe_load(f)
    robot_raw = raw.pop("robot", None)
    robot = RobotConfig(**robot_raw) if robot_raw else None
    return SceneConfig(**raw, robot=robot)
