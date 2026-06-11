"""Boot Isaac Sim via AppLauncher (same path Unitree's sim_main.py uses)."""

from __future__ import annotations

import argparse
import os
import socket

from isaaclab.app import AppLauncher

from scene.config import SceneConfig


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


def create_launcher_from_args(cli_args):
    livestream = 2 if cli_args.stream else 0
    os.environ["LIVESTREAM"] = str(livestream)
    if cli_args.stream and "PUBLIC_IP" not in os.environ:
        # AppLauncher defaults livestream publicEndpointAddress to 127.0.0.1,
        # so remote WebRTC clients pass signaling then lose the media session.
        # Advertise the host's default-route address instead (host networking).
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        os.environ["PUBLIC_IP"] = s.getsockname()[0]
        s.close()
        print(f"[sim-platform] livestream public endpoint: {os.environ['PUBLIC_IP']}")

    parser = argparse.ArgumentParser()
    AppLauncher.add_app_launcher_args(parser)
    app_args = parser.parse_args([])
    app_args.headless = not cli_args.stream
    app_args.enable_cameras = True
    app_args.device = "cuda:0"
    # IsaacSensor USD schema must register BEFORE Kit's first UsdSchemaRegistry
    # build (late RegisterPlugins can't add applied-API types), or the RTX
    # lidar ROS helper asserts on HasAPI(IsaacRtxLidarSensorAPI).
    app_args.kit_args = "--enable isaacsim.robot.schema"

    launcher = AppLauncher(app_args)
    return launcher
