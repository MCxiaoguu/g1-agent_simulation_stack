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

# ---------------------------------------------------------------------------
# 1. Parse CLI args
# ---------------------------------------------------------------------------
parser = argparse.ArgumentParser(prog="sim-platform")
parser.add_argument("--task", type=str, required=True,
                    help="Dotted path to Task class (e.g. tasks.open_cnc_door.OpenCNCDoor)")
parser.add_argument("--robot", type=str, required=True, choices=["g1", "g1d"],
                    help="Robot to spawn")
parser.add_argument("--serve", action="store_true",
                    help="Enable physics and run the sim loop")
parser.add_argument("--stream", action="store_true",
                    help="Enable WebRTC streaming")
parser.add_argument("--rtf", type=float, default=1.0,
                    help="Real-time factor target: sim time = rtf * wall time "
                         "(e.g. 0.5, 1.0, 2.0). <= 0 runs uncapped.")

args = parser.parse_args()

# ---------------------------------------------------------------------------
# 2. Boot Kit
# ---------------------------------------------------------------------------
from scene.sim_app import create_launcher_from_args

launcher = create_launcher_from_args(args)
app = launcher.app

# ---------------------------------------------------------------------------
# 3. Main (Kit-dependent imports available now)
# ---------------------------------------------------------------------------
def main() -> int:
    from scene.task import load_task
    from loop import run_serve

    ROBOTS = {
        "g1": "robot.g1.g1.G1Robot",
        "g1d": "robot.g1d.g1d.G1DRobot",
    }

    # Load task
    task = load_task(args.task)
    print(f"[sim-platform] Task: {args.task}")

    # Load robot class
    import importlib
    module_path, class_name = ROBOTS[args.robot].rsplit(".", 1)
    robot_cls = getattr(importlib.import_module(module_path), class_name)
    print(f"[sim-platform] Robot: {args.robot}")

    run_serve(task, app, robot_cls, serve=args.serve, stream=args.stream, rtf=args.rtf)
    return 0


sys.exit(main())
