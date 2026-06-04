"""CLI entry point — follows the Isaac Lab script pattern.

Module-level execution order:
  1. stdlib + project imports (Kit-free)
  2. Parse CLI args
  3. Boot Kit via AppLauncher
  4. Import Kit-dependent modules (now available)
  5. Run main()
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from scene.config import load_config
from scene.sim_app import create_launcher

# ---------------------------------------------------------------------------
# 1. Parse CLI args
# ---------------------------------------------------------------------------
parser = argparse.ArgumentParser(prog="sim-platform")
sub = parser.add_subparsers(dest="command", required=True)

load_cmd = sub.add_parser("load", help="Load a scene from a config file.")
load_cmd.add_argument("--config", type=Path, required=True)
load_cmd.add_argument("--stream", action="store_true",
                      help="Keep alive for WebRTC viewing after loading.")

serve_cmd = sub.add_parser("serve", help="Spawn G1 in scene and serve DDS+ZMQ bridge.")
serve_cmd.add_argument("--config", type=Path, required=True)

args = parser.parse_args()

# ---------------------------------------------------------------------------
# 2. Load config + boot Kit
# ---------------------------------------------------------------------------
cfg = load_config(args.config)

if args.command == "load" and args.stream and cfg.livestream == 0:
    cfg.livestream = 2

if args.command == "serve" and cfg.livestream == 0:
    cfg.livestream = 2

launcher = create_launcher(cfg)
app = launcher.app

# ---------------------------------------------------------------------------
# 3. Kit-dependent imports (Kit is running now)
# ---------------------------------------------------------------------------
from scene.loader import SceneLoader


# ---------------------------------------------------------------------------
# 4. Main
# ---------------------------------------------------------------------------
def main() -> int:
    if args.command == "load":
        handle = SceneLoader(app).load(cfg)

        if args.stream:
            print("[sim-platform] WebRTC stream active — connect at http://<host-ip>:8211")
            try:
                handle.run()
            except KeyboardInterrupt:
                print("\n[sim-platform] Shutting down")
            finally:
                handle.close()
        else:
            print(f"[sim-platform] Scene loaded. {handle.prim_count} prims. Exiting.")
            handle.close()
        return 0

    if args.command == "serve":
        # extras.bridge selects the command/state transport: "sonic" (default) = the
        # GEAR-SONIC ROS 2 ByteMultiArray path (robot/g1.py); "zmq" = the legacy
        # ZMQ/DDS + cmd_vel bridge (robot/g1_zmq.py, still the path for G1-D AGV).
        bridge = (cfg.extras or {}).get("bridge", "sonic")
        if bridge == "zmq":
            from robot.g1_zmq import run_g1_sim
        else:
            from robot.g1 import run_g1_sim
        run_g1_sim(cfg, app)
        return 0

    return 1


sys.exit(main())
