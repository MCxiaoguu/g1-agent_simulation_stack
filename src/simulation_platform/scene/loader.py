"""Scene loader — only import this module AFTER AppLauncher has booted Kit."""

from __future__ import annotations

import time

import isaacsim.core.utils.prims as prim_utils
import isaacsim.core.utils.stage as stage_utils
import omni.usd
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
from pxr import Gf, UsdGeom

from simulation_platform.scene.config import SceneConfig

#to handle both web and local path
def resolve_asset_path(raw: str) -> str:
    if raw.startswith("${NUCLEUS}"):
        return raw.replace("${NUCLEUS}", ISAAC_NUCLEUS_DIR, 1)
    if raw.startswith("http://") or raw.startswith("https://") or raw.startswith("omniverse://"):
        return raw
    if raw.startswith("/"):
        return "file://" + raw
    return raw


class SceneHandle:

    def __init__(self, app, stage):
        self.app = app
        self.stage = stage

    @property
    def prim_count(self) -> int:
        return len(list(self.stage.Traverse()))

    def run(self):
        print("[sim-platform] Entering update loop (Ctrl+C to exit)")
        while self.app.is_running():
            self.app.update()

    def close(self):
        self.app.close()


class SceneLoader:

    def __init__(self, app):
        self.app = app

    def load(self, cfg: SceneConfig) -> SceneHandle:
        asset_path = resolve_asset_path(cfg.asset_path)
        print(f"[sim-platform] Opening stage: {asset_path}")

        context = omni.usd.get_context()
        context.open_stage(asset_path)

        for _ in range(300):
            self.app.update()
            if context.get_stage_state() == omni.usd.StageState.OPENED:
                break
            time.sleep(0.1)
        else:
            raise RuntimeError(f"Stage failed to open within 30s: {asset_path}")

        stage = context.get_stage()

        if cfg.up_axis_fix:
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            root = stage.GetDefaultPrim()
            if root:
                xform = UsdGeom.Xformable(root)
                xform.ClearXformOpOrder()
                xform.AddRotateXOp().Set(-90.0)
                print("[sim-platform] Applied Y-up → Z-up rotation on root prim")

        if cfg.robot:
            robot_path = resolve_asset_path(cfg.robot.usd_path)
            print(f"[sim-platform] Spawning robot at {cfg.robot.prim_path} from {robot_path}")
            prim_utils.create_prim(
                cfg.robot.prim_path,
                usd_path=robot_path,
                translation=cfg.robot.translation,
                orientation=cfg.robot.rotation,
            )

        self.app.update()

        handle = SceneHandle(app=self.app, stage=stage)
        print(f"[sim-platform] Scene '{cfg.name}' loaded — {handle.prim_count} prims")
        return handle
