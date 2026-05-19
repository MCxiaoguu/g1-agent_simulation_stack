"""Boot Isaac Sim via AppLauncher (same path Unitree's sim_main.py uses)."""

from __future__ import annotations

import argparse
import os

from isaaclab.app import AppLauncher

from simulation_platform.scene.config import SceneConfig


def create_launcher(cfg: SceneConfig):
    os.environ["LIVESTREAM"] = str(cfg.livestream)
    os.environ["PUBLIC_IP"] = cfg.public_ip

    parser = argparse.ArgumentParser()
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args([])
    args.headless = cfg.headless
    args.enable_cameras = True
    args.device = cfg.device

    launcher = AppLauncher(args)
    return launcher
